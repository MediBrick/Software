/*
 * MediBrick Spirometer firmware for the Adafruit Feather ESP32-S3.
 * Based on Activity v2 startup, front panel and serial command handling.
 * USB and BLE report signed air flow, differential pressure, and battery status.
 *
 * This sketch coordinates the devices and holds the profile, session state,
 * command handlers, and output queues. SpirometerFlow and SpirometerPressure
 * own sensor samples and counters. SpirometerVolume holds the capture and
 * integration state. SpirometerPanel owns OLED transfers and gauge readings.
 */

#include <Arduino.h>
#include <BLESerial.h>
#include <Linereader.h>
#include <Preferences.h>
#include <RingBuffer.h>
#include <logger.h>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_attr.h>
#include <esp_sleep.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/task.h>

#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && !ARDUINO_USB_MODE
#include <USB.h>
#endif

#include "SpirometerFlow.h"
#include "SpirometerBatteryPolicy.h"
#include "SpirometerPanel.h"
#include "../../Common/PanelPages.h"
#include "SpirometerPressure.h"
#include "SpirometerVolume.h"

class CommandReply;

// =============== Board pins, timing defaults, and link limits ===============
// D9 is the wake button. D12 enables the 5 V flow sensor supply.
// ============================================================================

constexpr auto     kWakeButton           = GPIO_NUM_9;
constexpr auto     kBoostEnable          = GPIO_NUM_12;
constexpr uint32_t kDefaultSerialBaud    =  500000;
constexpr uint32_t kMinSerialBaud        =    9600;
constexpr uint32_t kMaxSerialBaud        = 2000000;
constexpr uint32_t kStandardI2cHz        =  100000;
constexpr uint32_t kFastI2cHz            =  400000;
constexpr uint32_t kSerialTriggerSeconds =       0;
constexpr uint32_t kStatusIntervalMs     =    1000;
constexpr uint32_t kSensorOutputIntervalMs =    40;
constexpr uint16_t kI2cTimeoutMs         =       5;
constexpr uint8_t  kDefaultSampleDecimation =    1;
constexpr size_t   kBleNameMax           =      21;
constexpr size_t   kStoredBleNameMax     =      24;
constexpr uint32_t kMinPayloadBps        =     500;
constexpr uint32_t kMaxPayloadBps        = 4000000;
constexpr uint32_t kDefaultUsbPayloadBps =  200000;
constexpr uint32_t kDefaultBlePayloadBps =   30000;
constexpr int8_t   kBlePowerAuto         =     127;
constexpr int8_t   kBlePowerMin          =     -24;
constexpr int8_t   kBlePowerMax          =       9;
constexpr uint32_t kBleStallMs           =    5000;
constexpr uint32_t kUsbDetachMs          =     100;
constexpr uint32_t kBleReplyDrainMs      =    1000;
constexpr uint32_t kBlePeerCloseMs       =    1500;
constexpr uint8_t  kDataUsb              =       1;
constexpr uint8_t  kDataBle              =       2;
constexpr uint8_t  kDataAll              = kDataUsb | kDataBle;
constexpr uint32_t kButtonDebounceMs     =      50;
constexpr uint32_t kSleepHoldMs          =    2000;
constexpr uint32_t kSleepNoticeMs        =     250;
constexpr uint32_t kPanelRefreshMs       =     200;
constexpr uint32_t kStemmaSettleMs       =     100;
constexpr uint32_t kBoostSettleMs        =     100;
constexpr uint32_t kInitialBatteryWaitMs =    1200;
constexpr uint32_t kFlowStartupRetryMs   =    1000;
constexpr uint8_t kFlowStartupRetries    =       3;
// This assembly has no qualified external-power input. USB CDC is a host session signal.
constexpr auto kBoardPowerSource = SpirometerBatteryPolicy::PowerSource::Unknown;

// ================ Saved profile layout and factory defaults =================
// Settings is the versioned NVS record. The offsets below protect migration from older profiles.
// ============================================================================

struct LinkSettings {
  uint8_t bleEnabled = 0;
  uint8_t bleMode = 3;
  int8_t blePower = kBlePowerAuto;
  uint8_t dataLinks = kDataUsb;
  uint8_t legacyDecimation = kDefaultSampleDecimation;
  uint8_t logLevel = LOG_LEVEL_INFO;
  char bleName[kStoredBleNameMax + 1] = "MediBrickSpirometer";
};

enum class CommandSource { Usb, Ble };
enum class SettingsRead { Loaded, Missing, Invalid };
enum class MeasurementMode : uint8_t { Off = 0, Pressure = 1, Flow = 2, Combined = 3 };

struct Settings {
  uint8_t version = 7;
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
  uint8_t usbDecimation = kDefaultSampleDecimation;
  uint8_t bleDecimation = kDefaultSampleDecimation;
  uint8_t linkReserved[2]{};
  uint32_t usbPayloadBps = kDefaultUsbPayloadBps;
  uint32_t blePayloadBps = kDefaultBlePayloadBps;
  uint8_t oledContrast = SpirometerPanel::kDefaultContrast;
  uint8_t panelReserved[3]{};
  uint8_t volumeEnabled = 0;
  uint8_t volumeProfileReserved[3]{};
};

constexpr Settings kDefaultSettings{};
static_assert(kDefaultSettings.links.bleName[kBleNameMax] == '\0', "Factory BLE name exceeds the shared limit.");
constexpr char kSettingsNamespace[] = "Spirometer";
constexpr char kLegacySettingsKey[] = "settings";
constexpr char kActiveProfileKey[] = "activeProfile";
constexpr const char *kProfileKeys[] = {"profile0", "profile1"};
constexpr uint8_t kNoProfileSlot = 0xff;
constexpr size_t kV1SettingsBytes = 40;
constexpr size_t kV2SettingsBytes = 44;
constexpr size_t kV3SettingsBytes = 52;
constexpr size_t kV4SettingsBytes = 56;
constexpr size_t kV5SettingsBytes = 64;
constexpr size_t kV6SettingsBytes = 68;
static_assert(offsetof(Settings, hostSerialBaud) == 36 &&
              offsetof(Settings, pressureAddress) == kV1SettingsBytes &&
              offsetof(Settings, mode) == kV2SettingsBytes && offsetof(Settings, volumeFactor) == 48 &&
              offsetof(Settings, usbDecimation) == kV3SettingsBytes &&
              offsetof(Settings, usbPayloadBps) == kV4SettingsBytes &&
              offsetof(Settings, oledContrast) == kV5SettingsBytes &&
              offsetof(Settings, volumeEnabled) == kV6SettingsBytes && sizeof(Settings) == 72,
              "Update the NVS schema when the settings layout changes.");

// =========== Active settings, device instances, and boot results ============
// settings holds the active profile in RAM. Run flags, start errors, and BootReport describe the current session.
// ============================================================================

Settings settings;
SpirometerPanel panel(Wire);
SpirometerFlow flowSensor;
SpirometerPressure pressureSensor;
SpirometerVolume volumeCapture;
uint16_t flowStartError = NoError;
struct ClockSetupFailure {
  uint32_t count = 0;
  const char *operation = nullptr;
  uint32_t requestedHz = 0;
  uint32_t recoveredHz = 0;
  const char *outcome = nullptr;
} clockSetupFailure;

struct PressureSetupFailure {
  uint32_t count = 0;
  const char *operation = nullptr;
  uint8_t address = 0;
  char transfer = 'A';
  int status = 0;
  const char *outcome = nullptr;
  int factoryStatus = UUtzinger_ELVH::kOk;
} pressureSetupFailure;
bool busReady = false;
bool busClosePending = false;
enum class I2cRestartResult { NotRun, CloseFailed, OpenFailed, Reopened };
struct I2cRestartReport {
  I2cRestartResult result = I2cRestartResult::NotRun;
  uint32_t attempts = 0;
  uint32_t clockHz = 0;
  uint32_t elapsedMs = 0;
  bool sdaHigh = false;
  bool sclHigh = false;
  bool flowRequested = false;
  bool pressureRequested = false;
  uint16_t flowError = NoError;
  int8_t pressureError = UUtzinger_ELVH::kOk;
  bool gaugeReady = false;
  bool displayReady = false;
  int8_t gaugeError = 0;
  int8_t displayError = 0;
};
I2cRestartReport i2cRestart;
bool measurementRequested = false;
bool flowPowerEnabled = false;
uint8_t flowStartupRetries = 0;
uint32_t lastFlowStartupAttemptMs = 0;
uint32_t lastStatusMs = 0;
uint64_t foregroundPasses = 0;
uint8_t usbStatusTicks = 0;
uint8_t bleStatusTicks = 0;

struct BootReport {
  SettingsRead settingsSource = SettingsRead::Missing;
  uint32_t clockHz = 0;
  uint16_t initialBatteryMv = 0;
  SpirometerBatteryPolicy::StartupAction batteryStartup = SpirometerBatteryPolicy::StartupAction::Unqualified;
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

// =================== Measurement modes and state labels =====================
// These helpers select the sensors for each mode and name the volume capture state.
// ============================================================================

const char *measurementModeName(MeasurementMode mode);
const char *measurementModeName(MeasurementMode mode) {
  switch (mode) {
    case MeasurementMode::Off: return "Off";
    case MeasurementMode::Pressure: return "Pressure";
    case MeasurementMode::Flow: return "Flow";
    case MeasurementMode::Combined: return "Flow + pressure";
  }
  return "Unknown mode";
}

bool hasFlow(MeasurementMode mode);
bool hasFlow(MeasurementMode mode) { return mode == MeasurementMode::Flow || mode == MeasurementMode::Combined; }

bool hasPressure(MeasurementMode mode);
bool hasPressure(MeasurementMode mode) { return mode == MeasurementMode::Pressure || mode == MeasurementMode::Combined; }

const char *volumeStateName() {
  switch (volumeCapture.state()) {
    case SpirometerVolume::State::Idle: return settings.volumeEnabled ? "waiting for flow" : "idle";
    case SpirometerVolume::State::Measuring: return "measuring";
    case SpirometerVolume::State::Held: return "held";
    case SpirometerVolume::State::Interrupted: return "interrupted";
  }
  return "unknown";
}

uint32_t i2cClockHz(const Settings &s) {
  return s.fastI2c ? kFastI2cHz : kStandardI2cHz;
}

// ======================= Profile storage and migration ======================
// Validate records, migrate older versions, and verify the inactive slot before selecting it.
// ============================================================================

bool printableBleName(const char *name) {
  if (*name == '\0') return false;
  for (; *name; ++name) {
    if (*name < ' ' || *name > '~') return false;
  }
  return true;
}

bool validSettings(const Settings &s) {
  return s.version == kDefaultSettings.version && s.autostart <= 1 && s.fastI2c <= 1 &&
         s.mode <= MeasurementMode::Combined &&
         s.volumeEnabled <= 1 && std::isfinite(s.volumeFactor) && s.volumeFactor > 0 &&
         s.hostSerialBaud >= kMinSerialBaud && s.hostSerialBaud <= kMaxSerialBaud &&
         s.links.bleEnabled <= 1 && s.links.bleMode <= 3 &&
         (s.links.blePower == kBlePowerAuto ||
          (s.links.blePower >= kBlePowerMin && s.links.blePower <= kBlePowerMax)) &&
         (s.links.dataLinks & ~kDataAll) == 0 && s.usbDecimation > 0 && s.bleDecimation > 0 &&
         SpirometerPressure::validAddress(s.pressureAddress) && SpirometerPressure::validTransfer(s.pressureTransfer) &&
         s.usbPayloadBps >= kMinPayloadBps && s.usbPayloadBps <= kMaxPayloadBps &&
         s.blePayloadBps >= kMinPayloadBps && s.blePayloadBps <= kMaxPayloadBps &&
         s.links.logLevel <= LOG_LEVEL_NONE && strnlen(s.links.bleName, sizeof(s.links.bleName)) <= kBleNameMax &&
         printableBleName(s.links.bleName);
}

SettingsRead readProfileBlob(Preferences &prefs, const char *key, Settings &result) {
  Settings stored = kDefaultSettings;
  const size_t length = prefs.getBytesLength(key);
  const uint8_t expectedVersion = length == kV1SettingsBytes ? 1 :
                                  length == kV2SettingsBytes ? 2 :
                                  length == kV3SettingsBytes ? 3 :
                                  length == kV4SettingsBytes ? 4 :
                                  length == kV5SettingsBytes ? 5 :
                                  length == kV6SettingsBytes ? 6 :
                                  length == sizeof(stored) ? kDefaultSettings.version : 0;
  if (expectedVersion == 0 ||
      prefs.getBytes(key, &stored, length) != length) return SettingsRead::Invalid;

  // Older records leave the appended fields at defaults.
  if (stored.version != expectedVersion) return SettingsRead::Invalid;
  if (expectedVersion <= 3) {
    stored.usbDecimation = stored.links.legacyDecimation;
    stored.bleDecimation = stored.links.legacyDecimation;
  }
  if (expectedVersion <= 4) {
    if (!memchr(stored.links.bleName, '\0', sizeof(stored.links.bleName)) ||
        !printableBleName(stored.links.bleName)) return SettingsRead::Invalid;
    stored.links.bleName[kBleNameMax] = '\0';
  }
  stored.version = kDefaultSettings.version;
  if (!validSettings(stored)) return SettingsRead::Invalid;

  result = stored;
  return SettingsRead::Loaded;
}

SettingsRead readSettings(Settings &result) {
  Preferences prefs;
  if (!prefs.begin(kSettingsNamespace, true)) return SettingsRead::Missing;

  if (prefs.isKey(kActiveProfileKey)) {
    const uint8_t slot = prefs.getUChar(kActiveProfileKey, kNoProfileSlot);
    if (slot >= sizeof(kProfileKeys) / sizeof(kProfileKeys[0])) return SettingsRead::Invalid;
    return readProfileBlob(prefs, kProfileKeys[slot], result);
  }

  // A staged slot without the selector was never committed. Fall back to the
  // legacy key until the first slot has been published.
  if (!prefs.isKey(kLegacySettingsKey)) return SettingsRead::Missing;
  return readProfileBlob(prefs, kLegacySettingsKey, result);
}

bool saveSettings(const Settings &s) {
  if (!validSettings(s)) return false;
  Preferences prefs;
  if (!prefs.begin(kSettingsNamespace, false)) return false;

  const uint8_t active = prefs.isKey(kActiveProfileKey) ? prefs.getUChar(kActiveProfileKey, kNoProfileSlot) : kNoProfileSlot;
  const uint8_t slot = active == 0 ? 1 : 0;
  const char *key = kProfileKeys[slot];
  Settings verified{};
  // Keep the selected slot or legacy key intact until the candidate verifies.
  return prefs.putBytes(key, &s, sizeof(s)) == sizeof(s) &&
         prefs.getBytes(key, &verified, sizeof(verified)) == sizeof(verified) &&
         memcmp(&s, &verified, sizeof(s)) == 0 &&
         prefs.putUChar(kActiveProfileKey, slot) == sizeof(slot);
}

bool clearSettings() {
  Preferences prefs;
  // This namespace is dedicated to Spirometer profiles.
  return prefs.begin(kSettingsNamespace, false) && prefs.clear();
}

// ====================== Firmware version and help menu ======================
// The help text determines how much space each output queue reserves for replies.
// ============================================================================

constexpr char kFirmwareVersion[] = "v0.1.0-rc.2";
constexpr char kHelpBorder[] = "===================================================================================";
constexpr char kHelpRows[][sizeof(kHelpBorder)] = {
    "| GENERAL COMMANDS                       | DATA AND START/STOP                    |",
    "|----------------------------------------|----------------------------------------|",
    "| ?: help screen                         | z: toggle data reporting on/off        |",
    "| s: show current settings               | zS / zs: USB reporting on / off        |",
    "| i: startup report and diagnostics      | zB / zb: BLE reporting on / off        |",
    "| x: reboot                              | zA / za: both links on / off           |",
    "| Button: tap to cycle display pages     | > / < / .: start, stop, toggle         |",
    "|  hold 2 s, release to sleep            | A: show acquisition status             |",
    "|  press to wake                         | A0 / A1: autostart off / on            |",
    "| l / l<0-5>: show / set logger level    | H: show data field headers             |",
    "|  0 debug, 1 info, 2 warning, 3 error   | A / A0 / A1: show / disable / enable   |",
    "|  4 critical, 5 none                    |  acquisition autostart at boot         |",
    "|========================================|========================================|",
    "| PERSISTENCE                            | MEASUREMENT MODES                      |",
    "|----------------------------------------|----------------------------------------|",
    "| Ps: save NVS settings                  | m: show the active mode                |",
    "| Pl: load NVS settings                  | m1: pressure only                      |",
    "| Pd: show NVS settings                  | m2: flow only                          |",
    "| Pc: clear NVS settings                 | m3: flow and pressure (default)        |",
    "| Pr: apply factory defaults in RAM      | m0: Off (stops acquisition)            |",
    "|========================================|========================================|",
    "| ENGINEERING: 5V Boost                  . B / B0 / B1: D12 boost status/off/on   |",
    "|========================================|========================================|",
    "| ENGINEERING: ELVH PRESSURE SENSOR      | VOLUME MEASUREMENT SETTINGS            |",
    "|----------------------------------------|----------------------------------------|",
    "| Q: pressure reading, Qs: ELVH status   | V: show capture status and result      |",
    "| Qa<address>: expected address (0x28)   | VS: start/resume volume in m2 or m3    |",
    "| Qt<A-D>: select transfer function (A)  | Vs: stop and hold volume               |",
    "| Qz: tare with equal port pressure      | Vz: clear the capture and result      |",
    "| Qz0: clear pressure tare               | Vc / Vc<factor>: show/set correction   |",
    "|========================================|========================================|",
    "| ENGINEERING: OLED                      | LINK: I2C                              |",
    "|----------------------------------------|----------------------------------------|",
    "| O / o: OLED on / off (this session)    | Lir: restart I2C controller            |",
    "| Oc / Oc<0-255>: OLED contrast          | Li / LI: I2C 100 / 400 kHz             |",
    "|========================================|========================================|",
    "| LINK: USB                              | Lsa / Lsa<n>: decimation 1..255        |",
    "|----------------------------------------| Lsu / Lsu<bytes/s>: throughput est.    |",
    "| Ls<baud>: 9600..2000000, at boot       .  500..4000000 bytes/s                  |",
    "|  ignored by native USB CDC             . Lsr: show nominal row rates            |",
    "| Lss: transport status                  .                                        |",
    "|========================================|========================================|",
    "| LINK: BLUETOOTH                        | Lbm<0-3>: BLE link mode, restarts rad  |",
    "|----------------------------------------|  0 Fast, 1 LowPower,                   |",
    "| Lb / LB: BLE stop / start (default off).  2 LongRange, 3 Balanced (default)     |",
    "| Lbn<name>: 1-21 ASCII, next radio start. Lba / Lba<n>: decimation 1..255        |",
    "| Lbp<dBm>: TX power, -24..+9 dBm        . Lbu / Lbu<bytes/s>: throughput est.    |",
    "| Lbpd: restore mode power, restarts rad .  500..4000000 bytes/s                  |",
    "| Lbs: transport status                  . Lbr: show nominal row rates            |",
    "|========================================|========================================|",
    "| Save settings with Ps to restore them at boot.                                  |",
    "===================================================================================",
};

// Count the title and its two borders, plus the query prefix and CRLF on every line.
constexpr size_t kReplyBytes = (sizeof(kHelpRows) / sizeof(kHelpRows[0]) + 3) *
                               (sizeof(kHelpBorder) - 1 + sizeof("[#] ") - 1 + 2);
constexpr size_t kQueueBytes = 8192;
constexpr size_t kWriteBytesPerPass = 256;
static_assert(kQueueBytes >= kReplyBytes + 3 * 1024, "Reserve at least 3 KiB for telemetry.");

// ============= USB and BLE queues, session state, and counters ==============
// These values track queued output, transport readiness, peer changes, and losses since boot.
// ============================================================================

using OutputQueue = RingBuffer<char, kQueueBytes>;
OutputQueue usbOutput;
OutputQueue bleOutput;
BLESerial ble;
bool bleOn = false;
char activeBleName[kBleNameMax + 1]{};
int8_t activeBlePower = kBlePowerAuto;
bool bleSubscribed = false;
bool dataReporting = false;
bool bleChangePending = false;
bool waitForBleReply = false;
uint32_t bleChangeAtMs = 0;
uint32_t bleReplyProgressMs = 0;
bool bleActionClosing = false;
bool bleShutdownIncomplete = false;
bool blePeerClosing = false;
bool blePeerTimedOut = false;
bool bleSessionWrote = false;
uint32_t blePeerCloseMs = 0;
uint32_t blePeerRetryMs = 0;
const char *bleLastFailure = nullptr;
bool bleRestorePrevious = false;
LinkSettings previousBleSettings;
char previousActiveBleName[kBleNameMax + 1]{};
std::atomic<uint32_t> bleSessionChanges{0};
std::atomic<uint32_t> blePeerDisconnects{0};
std::atomic<bool> bleCallbackSubscribed{false};
portMUX_TYPE bleInputLock = portMUX_INITIALIZER_UNLOCKED;
size_t staleBleInputBytes = 0;
uint32_t handledBleSessionChanges = 0;
uint32_t handledBleDisconnects = 0;
uint32_t bleRowsDropped = 0;
uint32_t bleStallDisconnects = 0;
uint32_t usbRowsDropped = 0;
uint32_t usbBytesAccepted = 0;
uint32_t bleBytesAccepted = 0;
uint32_t usbQueueResets = 0;
uint32_t usbReplyLosses = 0;
uint32_t bleReplyLosses = 0;
uint32_t formatLosses = 0;
bool usbBusPresent = false;
bool usbHostReady = false;
bool usbSessionSeen = false;
bool usbDetachPending = false;
uint32_t usbDetachAtMs = 0;
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && !ARDUINO_USB_MODE
std::atomic<uint32_t> usbMountGeneration{0};
uint32_t handledUsbMount = 0;
bool usbMountedAtSetup = false;
#endif

// =============== CSV telemetry and independent link decimation ==============
// Use cached sensor readings to format a row once and send it to each eligible link.
// ============================================================================

bool telemetryIncludesVolume() {
  return hasFlow(settings.mode) && settings.volumeEnabled;
}

void printTelemetryHeaders(Print &output) {
  const char *sensors;
  switch (settings.mode) {
    case MeasurementMode::Pressure: sensors = "pressure_time_us,pressure_mbar"; break;
    case MeasurementMode::Flow: sensors = "flow_time_us,flow_slm"; break;
    case MeasurementMode::Combined:
      sensors = "flow_time_us(optional),flow_slm(optional),pressure_time_us(optional),pressure_mbar(optional)";
      break;
    default:
      output.println("[#] No telemetry fields in the current configuration.");
      return;
  }
  output.printf("[#] SPIROMETER_FIELDS,%s%s\r\n", sensors,
                telemetryIncludesVolume() ? ",volume_l,max_inhaled_l(optional),min_exhaled_l(optional),tidal_l(optional)" : "");
}

bool usbDataEnabled() {
  return dataReporting && (settings.links.dataLinks & kDataUsb);
}

bool bleSessionReady() {
  return bleSubscribed && !blePeerClosing && !bleActionClosing &&
         bleSessionChanges.load() == handledBleSessionChanges && ble.isSubscribed();
}

bool bleDataEnabled() {
  return dataReporting && (settings.links.dataLinks & kDataBle) && bleSessionReady() && !bleChangePending;
}

size_t outputRoom(const OutputQueue &queue);
size_t outputRoom(const OutputQueue &queue) {
  return queue.capacity() - queue.available();
}

void serviceStatusLink(OutputQueue &queue, const char *row, size_t length, uint32_t &dropped);
void serviceStatusLink(OutputQueue &queue, const char *row, size_t length, uint32_t &dropped) {
  // Keep at most one drain pass of telemetry ahead of a command reply.
  if (queue.available() + length <= kWriteBytesPerPass) queue.push(row, length);
  else ++dropped;
}

bool selectStatusRow(uint8_t &ticks, uint8_t factor) {
  if (++ticks < factor) return false;
  ticks = 0;
  return true;
}

void serviceStatusOutput() {
  const bool usb = usbSessionSeen && usbDataEnabled();
  const bool ble = bleDataEnabled();
  if (!usb && !ble) return;

  const uint32_t now = millis();
  const uint32_t sampleTime = micros();
  const bool flowSelected = hasFlow(settings.mode);
  const bool pressureSelected = hasPressure(settings.mode);
  const auto *flow = measurementRequested && flowSelected && flowPowerEnabled
                         ? flowSensor.freshSample(sampleTime) : nullptr;
  const auto *pressure = measurementRequested && pressureSelected
                             ? pressureSensor.freshSample(sampleTime) : nullptr;
  const bool hasData = flow || pressure;
  const uint32_t interval = hasData ? kSensorOutputIntervalMs : kStatusIntervalMs;
  if (now - lastStatusMs < interval) return;
  lastStatusMs = now;

  if (!hasData) {
    const char *notice = "[#] No valid sensor data.\r\n";
    if (measurementRequested && settings.mode == MeasurementMode::Flow) {
      notice = "[ERROR] No valid flow data.\r\n";
    } else if (measurementRequested && settings.mode == MeasurementMode::Pressure) {
      notice = "[ERROR] No valid pressure data.\r\n";
    }
    const size_t length = strlen(notice);
    if (usb) serviceStatusLink(usbOutput, notice, length, usbRowsDropped);
    if (ble) serviceStatusLink(bleOutput, notice, length, bleRowsDropped);
    return;
  }

  const bool sendUsb = usb && selectStatusRow(usbStatusTicks, settings.usbDecimation);
  const bool sendBle = ble && selectStatusRow(bleStatusTicks, settings.bleDecimation);
  if (!sendUsb && !sendBle) return;

  char flowFields[40] = ",";
  if (flow) {
    snprintf(flowFields, sizeof(flowFields), "%lu,%.3f",
             static_cast<unsigned long>(flow->timeUs), flow->slm);
  }
  char pressureFields[40] = ",";
  if (pressure) {
    snprintf(pressureFields, sizeof(pressureFields), "%lu,%.3f",
             static_cast<unsigned long>(pressure->timeUs), pressureSensor.pressureMbar(*pressure));
  }
  char volumeFields[96]{};
  if (telemetryIncludesVolume()) {
    const auto volume = volumeCapture.liters(settings.volumeFactor);
    if (volume.hasBreath) {
      snprintf(volumeFields, sizeof(volumeFields), ",%.6g,%.6g,%.6g,%.6g",
               volume.current, volume.maximum, volume.minimum, volume.tidal);
    } else {
      snprintf(volumeFields, sizeof(volumeFields), ",%.6g,,,", volume.current);
    }
  }
  char row[sizeof(flowFields) + sizeof(pressureFields) + sizeof(volumeFields) + 2];
  const int formatted = snprintf(row, sizeof(row), "%s%s%s%s\r\n",
                                 flowSelected ? flowFields : "", flowSelected && pressureSelected ? "," : "",
                                 pressureSelected ? pressureFields : "", volumeFields);
  if (formatted <= 0 || static_cast<size_t>(formatted) >= sizeof(row)) {
    ++formatLosses;
    return;
  }
  const auto length = static_cast<size_t>(formatted);
  if (sendUsb) serviceStatusLink(usbOutput, row, length, usbRowsDropped);
  if (sendBle) serviceStatusLink(bleOutput, row, length, bleRowsDropped);
}

// =================== Command input and pending shutdown state ===============
// ============================================================================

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

struct SleepReport {
  bool attempted;
  bool cancelled;
  bool oledPresent;
  bool oledOff;
  bool gaugePresent;
  bool gaugeConfigRead;
  uint16_t gaugeHibernate;
  bool busClosed;
  bool busIsolated;
  bool boostHeldOff;
  bool stemmaHeldOff;
  bool neopixelHeldOff;
};
RTC_DATA_ATTR SleepReport sleepReport{};

// ================= Reply buffer and USB diagnostic sinks ====================
// ============================================================================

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
      if (!prefixStats) return append(data, length);
      constexpr uint8_t prefix[] = "[#] ";
      size_t written = 0;
      for (; written < length; ++written) {
        if (statsLineStart && !append(prefix, sizeof(prefix) - 1)) break;
        if (!append(data + written, 1)) break;
        statsLineStart = data[written] == '\n';
      }
      return written;
    }

    void printBleStats() {
      prefixStats = statsLineStart = true;
      ble.printStats(*this);
      if (!statsLineStart) println();
      prefixStats = false;
    }

    void diagnostic(int level, const char *format, ...) {
      if (logGetLevel() > level) return;
      static constexpr const char *labels[] = {"DEBUG", "INFO", "WARN", "ERROR", "CRITICAL"};
      va_list args;
      va_start(args, format);
      logVPrintLevellnTo(*this, labels[level], format, args);
      va_end(args);
    }

    void enqueue(OutputQueue &queue, uint32_t &losses) const {
      constexpr char error[] = "[ERROR] Command reply too long.\r\n";
      if (overflow) {
        ++losses;
        if (outputRoom(queue) >= sizeof(error) - 1) queue.push(error, sizeof(error) - 1);
      } else if (used && outputRoom(queue) >= used) {
        queue.push(buffer, used);
      } else if (used) {
        ++losses;
      }
    }

private:
    size_t append(const uint8_t *data, size_t length) {
      if (overflow || length > sizeof(buffer) - used) {
        overflow = true;
        return 0;
      }
      for (size_t i = 0; i < length; ++i) {
        if (data[i] == '\n' && (used == 0 || buffer[used - 1] != '\r')) {
          if (length - i == sizeof(buffer) - used) {
            overflow = true;
            return 0;
          }
          buffer[used++] = '\r';
        }
        buffer[used++] = static_cast<char>(data[i]);
      }
      return length;
    }

    char buffer[kReplyBytes];
    size_t used = 0;
    bool overflow = false;
    bool prefixStats = false;
    bool statsLineStart = true;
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
            line.text[used++] = '\r';
            line.text[used++] = '\n';
            line.length = used;
            if (!lines.push(line)) ++dropped;
          } else if (discard) {
            ++dropped;
          }
          used = 2;
          discard = false;
        } else if (data[i] != '\r') {
          if (used < sizeof(line.text) - 2) line.text[used++] = static_cast<char>(data[i]);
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

    void clear() {
      portENTER_CRITICAL(&lock);
      lines.clear();
      used = 2;
      discard = false;
      portEXIT_CRITICAL(&lock);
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

// ======================= BLE radio and peer lifecycle =======================
// Manage advertising, transmit power, reply drain, and foreground recovery after a peer change.
// ============================================================================

const char *bleModeName(uint8_t mode) {
  static constexpr const char *names[] = {"Fast", "LowPower", "LongRange", "Balanced"};
  return names[mode];
}

bool applyBlePower(int8_t dBm) {
  const int advertising = NimBLEDevice::getPower(PWR_ADV);
  const int scanning = NimBLEDevice::getPower(PWR_SCAN);
  const int connection = NimBLEDevice::getPower(PWR_CONN);
  if (advertising == 0xFF || scanning == 0xFF || connection == 0xFF) {
    LOGE("Could not read current BLE transmit power.");
    return false;
  }
  if (NimBLEDevice::setPower(dBm, PWR_ALL)) {
    activeBlePower = dBm;
    return true;
  }

  const bool restoredAdv = NimBLEDevice::setPower(advertising, PWR_ADV);
  const bool restoredScan = NimBLEDevice::setPower(scanning, PWR_SCAN);
  const bool restoredConn = NimBLEDevice::setPower(connection, PWR_CONN);
  if (!restoredAdv || !restoredScan || !restoredConn) LOGE("BLE transmit power rollback incomplete.");
  return false;
}

void noteBleSessionChange(bool disconnected) {
  // The host callback runs before a later GATT write can enter the RX ring.
  // Mark its current prefix so foreground cleanup can keep fresh commands.
  portENTER_CRITICAL(&bleInputLock);
  staleBleInputBytes = ble.getRxUsed();
  if (disconnected) ++blePeerDisconnects;
  ++bleSessionChanges;
  portEXIT_CRITICAL(&bleInputLock);
}

void startBle(const char *name) {
  if (bleOn || bleShutdownIncomplete) return;
  static constexpr BLESerial::Mode modes[] = {BLESerial::Mode::Fast, BLESerial::Mode::LowPower,
                                             BLESerial::Mode::LongRange, BLESerial::Mode::Balanced};
  ble.setPumpMode(BLESerial::PumpMode::Polling);
  ble.setDiagnosticOutput(bleDiagnostics);
  bleCallbackSubscribed = false;
  ble.setOnClientDisconnect([](const std::string &, uint16_t) {
    bleCallbackSubscribed = false;
    noteBleSessionChange(true);
  });
  ble.setOnSubscribeChanged([](bool subscribed) {
    if (bleCallbackSubscribed.exchange(subscribed) != subscribed) noteBleSessionChange(false);
  });
  bleOn = ble.begin(modes[settings.links.bleMode], name, BLESerial::Security::None);
  if (bleOn) {
    strlcpy(activeBleName, name, sizeof(activeBleName));
    activeBlePower = kBlePowerAuto;
    if (settings.links.blePower != kBlePowerAuto && !applyBlePower(settings.links.blePower)) {
      bleLastFailure = "BLE power override failed at radio start";
      settings.links.blePower = kBlePowerAuto;
      LOGE("BLE started without the requested transmit power. See Lbs for controller settings.");
    }
    LOGI("BLE advertising as %s.", name);
  } else {
    ble.end();
    bleShutdownIncomplete = NimBLEDevice::isInitialized();
    bleLastFailure = "BLE startup failed";
    LOGE("BLESerial start failed. USB is available.");
  }
}

void startConfiguredBle() {
  startBle(settings.links.bleName);
  if (bleOn || bleShutdownIncomplete) return;
  auto &link = settings.links;
  const auto &defaults = kDefaultSettings.links;
  if (link.bleMode == defaults.bleMode && link.blePower == defaults.blePower &&
      strcmp(link.bleName, defaults.bleName) == 0) return;
  link.bleMode = defaults.bleMode;
  link.blePower = defaults.blePower;
  strlcpy(link.bleName, defaults.bleName, sizeof(link.bleName));
  startBle(link.bleName);
  if (bleOn) {
    bleLastFailure = "BLE startup failed; factory radio parameters applied";
    LOGW("BLE started with factory radio parameters.");
  }
}

void discardBleInput(size_t remaining) {
  uint8_t discarded[kCommandBytesPerPass];
  while (remaining > 0) {
    const int count = ble.read(discarded, min(remaining, sizeof(discarded)));
    if (count <= 0) break;
    remaining -= count;
  }
}

void clearBleSession(bool discardAllInput = true) {
  bleOutput.clear();
  bleReader.reset();
  bleStatusTicks = 0;
  bleSessionWrote = false;
  if (!bleOn) return;
  if (discardAllInput) {
    portENTER_CRITICAL(&bleInputLock);
    discardBleInput(ble.getRxUsed());
    staleBleInputBytes = 0;
    portEXIT_CRITICAL(&bleInputLock);
  }
  if (!ble.discardPendingTx()) bleLastFailure = "Could not discard BLE library TX";
}

void stopBle() {
  if (bleOn) {
    clearBleSession();
    ble.end();
    bleShutdownIncomplete = NimBLEDevice::isInitialized();
    if (bleShutdownIncomplete) {
      bleLastFailure = "BLE host shutdown incomplete";
      LOGE("BLE host shutdown incomplete.");
    }
  }
  handledBleSessionChanges = bleSessionChanges.load();
  handledBleDisconnects = blePeerDisconnects.load();
  bleOn = false;
  activeBleName[0] = '\0';
  bleSubscribed = false;
  blePeerClosing = false;
  clearBleSession();
}

void rememberBleSettings() {
  if (!bleOn || bleChangePending) return;
  previousBleSettings = settings.links;
  previousBleSettings.bleMode = static_cast<uint8_t>(ble.getMode());
  previousBleSettings.blePower = activeBlePower;
  strlcpy(previousActiveBleName, activeBleName, sizeof(previousActiveBleName));
  bleRestorePrevious = true;
}

void scheduleBleChange(CommandSource source) {
  if (bleChangePending) {
    if (!bleActionClosing && (source == CommandSource::Ble || sleepPending)) waitForBleReply = true;
    return;
  }
  bleChangePending = true;
  waitForBleReply = source == CommandSource::Ble || sleepPending;
  bleActionClosing = false;
  bleChangeAtMs = bleReplyProgressMs = millis();
}

void serviceBleChange() {
  if (!bleChangePending) return;
  const uint32_t now = millis();
  if (!bleActionClosing && bleOn && ble.isConnected()) {
    const bool waiting = waitForBleReply && bleSessionReady() && (bleOutput.available() || ble.getTxUsed());
    if (waiting) bleReplyProgressMs = now;
    const uint32_t settleMs = constrain((ble.getWindowBaselineUs() + 499) / 500, 50UL, 250UL);
    if (waitForBleReply && bleSessionReady() && now - bleChangeAtMs < kBleReplyDrainMs &&
        (waiting || now - bleReplyProgressMs < settleMs)) return;
    if (waiting) LOGW("BLE reply drain timed out.");
    bleActionClosing = true;
    bleChangeAtMs = now;
    clearBleSession();
    if (!ble.disconnectClient()) bleLastFailure = "BLE action peer close request failed";
    return;
  }
  if (bleActionClosing && ble.isConnected()) {
    if (now - bleChangeAtMs < kBlePeerCloseMs) return;
    bleLastFailure = "BLE action peer close timed out";
    LOGW("BLE peer close timed out. Stopping the host.");
  }
  bleChangePending = false;
  stopBle();
  bleActionClosing = false;
  if (settings.links.bleEnabled && !rebootPending && !sleepPending && !bleShutdownIncomplete) {
    if (bleRestorePrevious) {
      startBle(settings.links.bleName);
      if (!bleOn && !bleShutdownIncomplete) {
        settings.links.bleMode = previousBleSettings.bleMode;
        settings.links.blePower = previousBleSettings.blePower;
        strlcpy(settings.links.bleName, previousBleSettings.bleName, sizeof(settings.links.bleName));
        startBle(previousActiveBleName);
        bleLastFailure = bleOn ? "BLE restart failed; previous radio restored" : "BLE restart and rollback failed";
      }
    } else {
      startConfiguredBle();
    }
  }
  bleRestorePrevious = false;
}

void closeBlePeer(uint32_t now) {
  blePeerClosing = true;
  blePeerTimedOut = false;
  blePeerCloseMs = blePeerRetryMs = now;
  clearBleSession();
  if (!ble.disconnectClient()) bleLastFailure = "BLE recovery peer close request failed";
}

void refreshBleSession() {
  if (!bleOn) return;
  const uint32_t now = millis();
  portENTER_CRITICAL(&bleInputLock);
  const uint32_t changes = bleSessionChanges.load();
  const uint32_t disconnects = blePeerDisconnects.load();
  if (changes != handledBleSessionChanges) {
    discardBleInput(staleBleInputBytes);
    staleBleInputBytes = 0;
  }
  portEXIT_CRITICAL(&bleInputLock);
  if (changes != handledBleSessionChanges) {
    handledBleSessionChanges = changes;
    const bool peerEnded = disconnects != handledBleDisconnects || !ble.isConnected();
    handledBleDisconnects = disconnects;
    if (peerEnded) blePeerClosing = false;
    // The controller can retain submitted notifications after unsubscribe.
    if (!peerEnded && !blePeerClosing && !bleActionClosing && bleSessionWrote) closeBlePeer(now);
    else clearBleSession(false);
  }
  if (blePeerClosing && !ble.isConnected()) blePeerClosing = false;
  if (blePeerClosing && !bleChangePending) {
    if (!blePeerTimedOut && now - blePeerCloseMs >= kBlePeerCloseMs) {
      blePeerTimedOut = true;
      bleLastFailure = "BLE recovery peer close timed out";
      LOGW("BLE peer close timed out. Waiting for disconnect.");
    }
    if (now - blePeerRetryMs >= 250) {
      blePeerRetryMs = now;
      ble.disconnectClient();
    }
  }
  bleSubscribed = !blePeerClosing && !bleActionClosing && bleSessionChanges.load() == changes && ble.isSubscribed();
}

void checkBleProgress() {
  static uint32_t previousBytes = 0, progressAtMs = 0, watchedSession = 0;
  static bool watching = false;
  const uint32_t now = millis();
  const uint32_t sent = ble.getBytesTx();
  const bool watch = bleSessionReady() && !bleChangePending && (bleOutput.available() || ble.getTxUsed());
  if (!watch || !watching || sent != previousBytes || watchedSession != handledBleSessionChanges) {
    progressAtMs = now;
  } else if (now - progressAtMs >= kBleStallMs) {
    ++bleStallDisconnects;
    bleLastFailure = "BLE output stalled";
    LOGW("BLE transmit stalled. Closing the peer.");
    closeBlePeer(now);
  }
  watching = watch;
  watchedSession = handledBleSessionChanges;
  previousBytes = sent;
}

// Apply radio and logging changes independently of bus settings.
void applyLinkSettings(const LinkSettings &previous, CommandSource source, CommandReply &output) {
  const auto &next = settings.links;
  logSetLevel(next.logLevel);
  if (next.dataLinks == 0) dataReporting = false;
  const bool restart = bleOn && (next.bleMode != static_cast<uint8_t>(ble.getMode()) ||
                                strcmp(next.bleName, activeBleName) != 0 ||
                                (next.blePower == kBlePowerAuto && next.blePower != previous.blePower));
  if (restart || bleOn != static_cast<bool>(next.bleEnabled)) {
    bleRestorePrevious = false;
    scheduleBleChange(source);
  } else if (bleOn && next.blePower != previous.blePower && !applyBlePower(next.blePower)) {
    settings.links.blePower = previous.blePower;
    output.diagnostic(LOG_LEVEL_ERROR, "Could not apply profile BLE transmit power. See Lbs for controller settings.");
  }
}

// =============== Help, status, and one-shot query replies ===================
// Format operator-facing replies for help, link status, sensor readings, profiles, and boot diagnostics.
// ============================================================================

void printHelp(Print &output) {
  output.printf("[#] %s\r\n", kHelpBorder);
  output.printf("[#] | %-56s %22s |\r\n", "MediBrick Spirometer Firmware", kFirmwareVersion);
  output.printf("[#] %s\r\n", kHelpBorder);
  for (const auto &line : kHelpRows) output.printf("[#] %s\r\n", line);
}

const char *bleState() {
  if (bleShutdownIncomplete) return "shutdown incomplete";
  if (!bleOn) return "OFF";
  if (blePeerClosing || bleActionClosing) return "closing peer";
  if (bleSessionReady()) return "subscribed";
  return ble.isConnected() ? "CONNECTED" : "READY";
}

void printTransportStatus(Print &output, bool usb) {
  const auto &queue = usb ? usbOutput : bleOutput;
  output.printf("[#] %s queue %u/%u bytes. Telemetry drops %lu. Reply losses %lu. Accepted by %s %lu bytes.\n",
                usb ? "USB" : "BLE", static_cast<unsigned>(queue.available()), static_cast<unsigned>(queue.capacity()),
                static_cast<unsigned long>(usb ? usbRowsDropped : bleRowsDropped),
                static_cast<unsigned long>(usb ? usbReplyLosses : bleReplyLosses), usb ? "USB driver" : "BLESerial",
                static_cast<unsigned long>(usb ? usbBytesAccepted : bleBytesAccepted));
  if (usb) {
    output.printf("[#] USB bus %s. Host %s. Confirmed detach resets %lu. Firmware/BLE diagnostic losses %lu/%lu.\n",
                  usbBusPresent ? "present" : "absent", usbHostReady ? "ready" : "waiting",
                  static_cast<unsigned long>(usbQueueResets), static_cast<unsigned long>(firmwareDiagnostics.droppedLines()),
                  static_cast<unsigned long>(bleDiagnostics.droppedLines()));
  } else {
    output.printf("[#] BLE %s. Stall disconnects %lu.\n", bleState(), static_cast<unsigned long>(bleStallDisconnects));
    if (bleLastFailure) output.printf("[#] BLE last transition failure: %s.\n", bleLastFailure);
  }
}

void printSampleTiming(Print &output, const char *name, bool running, bool fresh, uint32_t targetUs,
                       uint32_t startMs, uint32_t lastSampleMs, uint32_t accepted) {
  const uint32_t now = millis();
  const uint32_t elapsed = now - startMs;
  if (running && elapsed) {
    output.printf("[#] %s poll target %.1f Hz. Accepted %.1f samples/s over %lu ms of current run.\n",
                  name, 1000000.0 / targetUs, 1000.0 * accepted / elapsed, static_cast<unsigned long>(elapsed));
  } else {
    output.printf("[#] %s poll target %.1f Hz. Observed rate unavailable.\n", name, 1000000.0 / targetUs);
  }
  if (running && accepted) {
    output.printf("[#] %s last accepted sample %lu ms ago (%s).\n", name,
                  static_cast<unsigned long>(now - lastSampleMs), fresh ? "fresh" : "stale");
  }
}

const char *flowState() {
  if (!hasFlow(settings.mode)) return "off";
  if (!flowPowerEnabled) return "power off";
  if (!measurementRequested) return "paused";
  if (!busReady) return "I2C unavailable";
  if (!flowSensor.running()) return "start failed";
  if (flowSensor.readBackoff()) return "read retry backoff";
  return flowSensor.freshSample(micros()) ? "running" : "waiting for valid flow";
}

const char *pressureState() {
  if (!hasPressure(settings.mode)) return "off";
  if (!measurementRequested) return "paused";
  if (!busReady) return "I2C unavailable";
  if (!pressureSensor.running()) return "start failed";
  if (pressureSensor.readBackoff()) return "read retry backoff";
  return pressureSensor.freshSample(micros()) ? "running" : "waiting for valid pressure";
}

void printPressureSettings(const Settings &s, Print &output) {
  output.printf("[#] ELVH range %.0f to %.0f mbar. Address Qa0x%02X. Transfer Qt%c.\n",
                SpirometerPressure::kPressureMinMbar, SpirometerPressure::kPressureMaxMbar,
                static_cast<unsigned>(s.pressureAddress), s.pressureTransfer);
}

void printPressureStatus(Print &output) {
  printPressureSettings(settings, output);
  const auto &tare = pressureSensor.tare();
  const char *tareState = "off";
  switch (tare.state) {
    case SpirometerPressure::TareState::Off: break;
    case SpirometerPressure::TareState::Collecting: tareState = "collecting"; break;
    case SpirometerPressure::TareState::Applied: tareState = "applied"; break;
    case SpirometerPressure::TareState::Incomplete: tareState = "incomplete (previous zero retained)"; break;
  }
  output.printf("[#] ELVH tare %s. Zero %+.3f mbar. %u samples, span %.3f mbar.\n",
                tareState, tare.zeroMbar, static_cast<unsigned>(tare.samples), tare.maxMbar - tare.minMbar);
  const auto &stats = pressureSensor.stats();
  output.printf("[#] Pressure %s. Reads %lu, stale %lu, errors %lu, last error %d.\n",
                pressureState(), static_cast<unsigned long>(stats.samples), static_cast<unsigned long>(stats.stale),
                static_cast<unsigned long>(stats.errors), stats.lastError);
  output.printf("[#] ELVH max poll/accepted gap %lu/%lu us. Max read %lu us.\n",
                static_cast<unsigned long>(stats.maxPollGapUs), static_cast<unsigned long>(stats.maxSampleGapUs),
                static_cast<unsigned long>(stats.maxReadUs));
  if (pressureSetupFailure.count) {
    const auto &failure = pressureSetupFailure;
    output.printf("[#] ELVH setup failures %lu since boot. Last %s Qa0x%02X Qt%c, driver %d. %s.\n",
                  static_cast<unsigned long>(failure.count), failure.operation,
                  static_cast<unsigned>(failure.address), failure.transfer, failure.status, failure.outcome);
    if (failure.factoryStatus != UUtzinger_ELVH::kOk) {
      output.printf("[#] ELVH factory probe also failed, driver %d.\n", failure.factoryStatus);
    }
  }
  printSampleTiming(output, "ELVH", pressureSensor.running(), pressureSensor.freshSample(micros()) != nullptr,
                    SpirometerPressure::kPollIntervalUs, stats.startedMs, stats.lastSampleMs, stats.samples);
}

void printPressureReading(Print &output) {
  const auto *sample = pressureSensor.freshSample(micros());
  if (sample) {
    output.printf("[#] Pressure %+.3f mbar, sensor temperature %.2f C, raw %u.\n",
                  pressureSensor.pressureMbar(*sample), sample->reading.temperature_C,
                  static_cast<unsigned>(sample->reading.pressureCounts));
  } else {
    output.printf("[#] Pressure reading unavailable (%s).\n", pressureState());
  }
}

void printFlowIdentity(Print &output) {
  const auto &identity = flowSensor.identity();
  output.printf("[#] Flow sensor configured as SFM3300-D at 0x%02X.\n",
                static_cast<unsigned>(SpirometerFlow::kAddress));
  if (!identity.attempted) {
    output.println("[#] Flow sensor identity unavailable. I2C probe not run.");
    return;
  }
  if (identity.serialError) {
    output.printf("[#] Flow serial number unavailable (0x%04X).\n", static_cast<unsigned>(identity.serialError));
  } else {
    output.printf("[#] Flow serial number %lu.\n", static_cast<unsigned long>(identity.serial));
  }
  if (identity.articleError) {
    output.printf("[#] Flow article number unavailable (0x%04X).\n", static_cast<unsigned>(identity.articleError));
  } else {
    output.printf("[#] Flow article number %lu (0x%08lX).\n", static_cast<unsigned long>(identity.article),
                  static_cast<unsigned long>(identity.article));
  }
  if (identity.calibrationError) {
    output.printf("[#] Flow factory calibration unavailable (0x%04X).\n",
                  static_cast<unsigned>(identity.calibrationError));
  } else {
    output.printf("[#] Flow factory scale %u, offset %u.\n",
                  static_cast<unsigned>(identity.scale), static_cast<unsigned>(identity.offset));
  }
  output.println("[#] Active flow air scale 120 counts/slm, offset 32768 counts.");
}

void printVolumeStatus(Print &output) {
  output.printf("[#] Volume %s. Correction factor Vc%.9g.\n", volumeStateName(), settings.volumeFactor);
  const auto volume = volumeCapture.liters(settings.volumeFactor);
  output.printf("[#] Current %.6g L.\n", volume.current);
  if (volume.hasBreath) {
    output.printf("[#] Last breath max inhaled %.6g L, min exhaled %.6g L, tidal %.6g L.\n",
                  volume.maximum, volume.minimum, volume.tidal);
  } else {
    output.println("[#] Last breath unavailable.");
  }
}

void printSettings(const Settings &s, Print &output) {
  output.printf("[#] Profile mode %s. Selected telemetry links USB %s, BLE %s.\n",
                measurementModeName(s.mode), s.links.dataLinks & kDataUsb ? "on" : "off",
                s.links.dataLinks & kDataBle ? "on" : "off");
  output.println("[#] UART baud applies at reboot and is ignored by native USB CDC.");
  output.println("[#] The BLE name applies at the next radio start.");
  output.printf("[#] m%u\r\n[#] A%u\r\n[#] Ls%lu\r\n[#] %s\r\n",
                static_cast<unsigned>(s.mode), static_cast<unsigned>(s.autostart),
                static_cast<unsigned long>(s.hostSerialBaud), s.fastI2c ? "LI" : "Li");
  output.printf("[#] Lsa%u\r\n[#] Lba%u\r\n",
                static_cast<unsigned>(s.usbDecimation), static_cast<unsigned>(s.bleDecimation));
  output.printf("[#] Lsu%lu\r\n[#] Lbu%lu\r\n",
                static_cast<unsigned long>(s.usbPayloadBps), static_cast<unsigned long>(s.blePayloadBps));
  output.printf("[#] Qa0x%02X\r\n[#] Qt%c\r\n[#] Vc%.9g\r\n",
                static_cast<unsigned>(s.pressureAddress), s.pressureTransfer, s.volumeFactor);
  output.printf("[#] %s\r\n", s.volumeEnabled ? "VS" : "Vs");
  output.printf("[#] Oc%u\r\n", static_cast<unsigned>(s.oledContrast));
  output.printf("[#] Lbn%s\r\n[#] Lbm%u\r\n", s.links.bleName, static_cast<unsigned>(s.links.bleMode));
  if (s.links.blePower == kBlePowerAuto) output.println("[#] Lbpd");
  else output.printf("[#] Lbp%d\r\n", s.links.blePower);
  output.printf("[#] %s\r\n[#] l%u\r\n", s.links.bleEnabled ? "LB" : "Lb",
                static_cast<unsigned>(s.links.logLevel));
}

void printBootReport(Print &output) {
  const char *profile = bootReport.settingsSource == SettingsRead::Loaded ? "saved settings" :
                        bootReport.settingsSource == SettingsRead::Invalid ? "defaults (invalid saved settings)" :
                        "defaults";
  output.printf("[#] Spirometer %s startup from %s using %s.\n", kFirmwareVersion,
                bootReport.wokeFromButton ? "D9 wake" : "reset", profile);
  if (bootReport.clockHz) {
    output.printf("[#] I2C %lu kHz. OLED %s. MAX17048 %s.\n",
                  static_cast<unsigned long>(bootReport.clockHz / 1000),
                  bootReport.displayReady ? "ready" : "unavailable",
                  bootReport.gaugeReady ? "ready" : "unavailable");
  } else {
    output.println("[#] I2C setup failed at boot.");
  }
  if (!bootReport.displayReady) {
    output.println("[#] Warning: OLED unavailable at boot. Check that a charged battery is connected.");
    output.println("[#] The 5 V flow sensor requires the battery. With the 5 V rail unpowered, the OLED and ELVH can also fail on the shared I2C bus.");
    output.println("[#] With the battery connected, send B1 then Lir to enable the boost and retry I2C.");
  }
  output.printf("[#] Startup mode m%u %s. BLE %s. Flow %s. Pressure %s.\n",
                static_cast<unsigned>(bootReport.mode), measurementModeName(bootReport.mode),
                bootReport.bleReady ? "ready" : bootReport.bleRequested ? "failed" : "off",
                !hasFlow(bootReport.mode) ? "off" : bootReport.flowStarted ? "started" :
                    bootReport.measurementRequested ? "unavailable" : "paused",
                !hasPressure(bootReport.mode) ? "off" : bootReport.pressureStarted ? "started" :
                    bootReport.measurementRequested ? "unavailable" : "paused");
}

void printResourceTiming(Print &output) {
  constexpr int64_t kMinWindowUs = 250000;
  static int64_t previousUs = 0;
  static uint64_t previousPasses = 0;
  const int64_t nowUs = esp_timer_get_time();
  const int64_t elapsedUs = nowUs - previousUs;
  if (previousUs && elapsedUs < kMinWindowUs) {
    output.println("[#] Loop/CPU window too short. Wait at least 250 ms between snapshots.");
    return;
  }
  const bool hasWindow = previousUs != 0;
  if (hasWindow) {
    output.printf("[#] Foreground %.1f passes/s over %.3f s since previous snapshot.\n",
                  (foregroundPasses - previousPasses) * 1000000.0 / elapsedUs, elapsedUs / 1000000.0);
  } else output.println("[#] Loop/CPU timing baseline stored. Repeat i in at least 250 ms.");
#if !CONFIG_FREERTOS_SMP && configGENERATE_RUN_TIME_STATS && INCLUDE_xTaskGetIdleTaskHandle && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER
  using IdleCounter = configRUN_TIME_COUNTER_TYPE;
  static IdleCounter previousIdle[configNUMBER_OF_CORES]{};
  const bool idleWindow = hasWindow && static_cast<uint64_t>(elapsedUs) <= std::numeric_limits<IdleCounter>::max();
  for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
    const IdleCounter idle = ulTaskGetIdleRunTimeCounterForCore(core);
    if (idleWindow) {
      const IdleCounter delta = idle - previousIdle[core];
      // Idle accounting is updated at task switches and can straddle a snapshot.
      const double busy = delta >= static_cast<uint64_t>(elapsedUs)
                              ? 0.0 : 100.0 * (1.0 - static_cast<double>(delta) / elapsedUs);
      output.printf("[#] CPU core %d estimated busy %.1f%% over the same window.\n", static_cast<int>(core), busy);
    }
    previousIdle[core] = idle;
  }
  if (hasWindow && !idleWindow) output.println("[#] CPU estimate unavailable. Window exceeds idle counter range.");
#else
  output.println("[#] Per-core CPU idle runtime unavailable on this build.");
#endif
  previousUs = nowUs;
  previousPasses = foregroundPasses;
}

void printI2cInfo(Print &output) {
  output.printf("[#] Shared I2C. Controller %s. Profile %lu kHz. Active %lu kHz.\n",
                busReady ? "online" : busClosePending ? "close pending" : "offline",
                static_cast<unsigned long>(i2cClockHz(settings) / 1000),
                static_cast<unsigned long>(busReady ? Wire.getClock() / 1000 : 0));
  if (clockSetupFailure.count) {
    const auto &failure = clockSetupFailure;
    output.printf("[#] I2C clock failures %lu since boot. Last %s requested %lu kHz. %s. Active then %lu kHz.\n",
                  static_cast<unsigned long>(failure.count), failure.operation,
                  static_cast<unsigned long>(failure.requestedHz / 1000), failure.outcome,
                  static_cast<unsigned long>(failure.recoveredHz / 1000));
  }
  if (i2cRestart.result != I2cRestartResult::NotRun) {
    const auto &r = i2cRestart;
    const char *outcome = r.result == I2cRestartResult::Reopened ? "reopened" :
                          r.result == I2cRestartResult::CloseFailed ? "close failed" : "open failed";
    output.printf("[#] I2C last restart %s at %lu kHz in %lu ms (attempt %lu).\n",
                  outcome, static_cast<unsigned long>(r.clockHz / 1000),
                  static_cast<unsigned long>(r.elapsedMs), static_cast<unsigned long>(r.attempts));
    if (r.result != I2cRestartResult::CloseFailed) {
      output.printf("[#] I2C pins after release: SDA %s, SCL %s.\n", r.sdaHigh ? "high" : "low",
                    r.sclHigh ? "high" : "low");
    }
    if (r.result == I2cRestartResult::Reopened) {
      output.printf("[#] I2C restart SFM3300-D %s (0x%04X), ELVH %s (%d), MAX17048 %s (%d), OLED %s (%d).\n",
                    !r.flowRequested ? "skipped" : r.flowError ? "unavailable" : "resumed",
                    static_cast<unsigned>(r.flowError),
                    !r.pressureRequested ? "skipped" : r.pressureError ? "unavailable" : "resumed", r.pressureError,
                    r.gaugeReady ? "ready" : "unavailable", r.gaugeError,
                    r.displayReady ? "ready" : "unavailable", r.displayError);
    }
  }
}

void printSystemInfo(Print &output) {
  output.println("[#] Boot and resources");
  printBootReport(output);
  output.printf("[#] Board %s. Reset reason %d. Uptime %lu ms.\n", ARDUINO_BOARD,
                static_cast<int>(esp_reset_reason()), static_cast<unsigned long>(millis()));
  constexpr uint32_t heapCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  output.printf("[#] Internal 8-bit heap free/minimum/largest %u/%u/%u bytes.\n",
                static_cast<unsigned>(heap_caps_get_free_size(heapCaps)),
                static_cast<unsigned>(heap_caps_get_minimum_free_size(heapCaps)),
                static_cast<unsigned>(heap_caps_get_largest_free_block(heapCaps)));
  printResourceTiming(output);
  output.println("[#] Acquisition. Accepted sample counts precede link decimation and reset at sensor start.");
  printAcquisitionStatus(output);
  printFlowIdentity(output);
  const auto &flowStats = flowSensor.stats();
  output.printf("[#] Flow reads %lu, errors %lu, max poll/accepted gap %lu/%lu us. Max read %lu us. Last read error 0x%04X.\n",
                static_cast<unsigned long>(flowStats.samples), static_cast<unsigned long>(flowStats.errors),
                static_cast<unsigned long>(flowStats.maxPollGapUs), static_cast<unsigned long>(flowStats.maxSampleGapUs),
                static_cast<unsigned long>(flowStats.maxReadUs),
                static_cast<unsigned>(flowStats.lastReadError));
  const auto &gaps = flowStats.sampleGaps;
  output.printf("[#] SFM3300-D accepted gaps ms [0,1) [1,2) [2,5) [5,10) [10,20] >20: %lu %lu %lu %lu %lu %lu.\n",
                static_cast<unsigned long>(gaps[0]), static_cast<unsigned long>(gaps[1]),
                static_cast<unsigned long>(gaps[2]), static_cast<unsigned long>(gaps[3]),
                static_cast<unsigned long>(gaps[4]), static_cast<unsigned long>(gaps[5]));
  printSampleTiming(output, "SFM3300-D", flowSensor.running(), flowSensor.freshSample(micros()) != nullptr,
                    SpirometerFlow::kPollIntervalUs, flowStats.startedMs, flowStats.lastSampleMs, flowStats.samples);
  output.println("[#] Sensor interrupt and source-loss counts unavailable on these polled interfaces.");
  if (flowStartError) output.printf("[#] Flow start error 0x%04X.\n", static_cast<unsigned>(flowStartError));
  if (flowStartupRetries) output.printf("[#] Flow startup retries left %u.\n", static_cast<unsigned>(flowStartupRetries));
  printPressureStatus(output);
  printVolumeStatus(output);
  printI2cInfo(output);
  output.println("[#] Panel");
  const auto &battery = panel.battery();
  if (battery.valid) {
    output.printf("[#] Battery %.2f V, %.1f%%, %+.2f%%/h. Age %lu ms.\n",
                  battery.voltage, battery.percent, battery.changePerHour,
                  static_cast<unsigned long>(millis() - battery.updatedMs));
  } else {
    output.printf("[#] Battery %s.\n", panel.hasGauge() ? "reading unavailable" : "gauge unavailable");
  }
  output.printf("[#] OLED %s. Session request %s. Contrast Oc%u.\n",
                !panel.hasDisplay() ? "unavailable" : !panel.displayPowerKnown() ? "state unknown" :
                panel.displayOn() ? "on" : "off",
                panel.displayRequested() ? "on" : "off", static_cast<unsigned>(settings.oledContrast));
  const auto &gaugeTiming = panel.gaugeTiming();
  const auto &displayTiming = panel.displayTiming();
  output.printf("[#] OLED frame I2C bytes sent since boot: %lu.\n", static_cast<unsigned long>(panel.displayFrameBytes()));
  output.printf("[#] Panel errors battery %lu, OLED %lu, max I2C service %lu us.\n",
                static_cast<unsigned long>(panel.batteryErrors()),
                static_cast<unsigned long>(panel.displayErrors()),
                static_cast<unsigned long>(std::max(gaugeTiming.maxUs, displayTiming.maxUs)));
  output.printf("[#] Panel I2C service since boot: MAX17048 %lu attempts, %llu total us, %lu max us. "
                "OLED %lu attempts, %llu total us, %lu max us.\n",
                static_cast<unsigned long>(gaugeTiming.attempts),
                static_cast<unsigned long long>(gaugeTiming.totalUs), static_cast<unsigned long>(gaugeTiming.maxUs),
                static_cast<unsigned long>(displayTiming.attempts),
                static_cast<unsigned long long>(displayTiming.totalUs), static_cast<unsigned long>(displayTiming.maxUs));
  output.printf("[#] Last panel error codes: gauge %d, OLED %d.\n",
                panel.lastGaugeError(), panel.lastDisplayError());
  if (panel.gaugeSetupFailures() || panel.displaySetupFailures()) {
    output.printf("[#] Panel setup failures since boot. MAX17048 %lu (last %d), OLED %lu (last %d).\n",
                  static_cast<unsigned long>(panel.gaugeSetupFailures()), panel.lastGaugeSetupError(),
                  static_cast<unsigned long>(panel.displaySetupFailures()), panel.lastDisplaySetupError());
  }
  output.printf("[#] Power. D12 flow supply %s.\n", flowPowerEnabled ? "on" : "off");
  if (bootReport.initialBatteryMv) {
    output.printf("[#] Battery before acquisition %u mV.\n", static_cast<unsigned>(bootReport.initialBatteryMv));
  } else output.println("[#] Battery before acquisition unavailable.");
  if (bootReport.batteryStartup == SpirometerBatteryPolicy::StartupAction::Unqualified) {
    output.println("[#] Automatic battery protection inactive. External-power input unverified.");
  }
  if (sleepReport.attempted) {
    const auto &r = sleepReport;
    output.printf("[#] Manual sleep %s. OLED pump %s. I2C closed %s, isolated %s.\n",
                  r.cancelled ? "cancelled" : "entered", !r.oledPresent ? "unavailable" :
                  r.oledOff ? "off acknowledged" : "off command failed",
                  r.busClosed ? "yes" : "no", r.busIsolated ? "yes" : "no");
    output.printf("[#] Sleep power holds. D12 %s. STEMMA %s. NeoPixel %s.\n",
                  r.boostHeldOff ? "off" : "unconfirmed", r.stemmaHeldOff ? "off" : "unconfirmed",
                  r.neopixelHeldOff ? "off" : "unconfirmed");
    if (r.gaugeConfigRead) {
      output.printf("[#] Sleep MAX17048 HIBRT 0x%04X. Autonomous hibernate configuration preserved.\n",
                    static_cast<unsigned>(r.gaugeHibernate));
    } else {
      output.printf("[#] Sleep MAX17048 %s.\n", r.gaugePresent ? "HIBRT read failed" : "unavailable");
    }
  }
  output.printf("[#] Links. Reporting %s. USB selected %s. BLE selected %s. CSV format losses %lu.\n",
                dataReporting ? "on" : "off", settings.links.dataLinks & kDataUsb ? "yes" : "no",
                settings.links.dataLinks & kDataBle ? "yes" : "no",
                static_cast<unsigned long>(formatLosses));
  printTransportStatus(output, true);
  printTransportStatus(output, false);
}

// ================== Shared I2C bus and sensor acquisition ===================
// The sketch decides which sensors run. The flow and pressure modules perform their device transactions.
// ============================================================================

bool configureBus(uint32_t clockHz) {
  if (busClosePending) return false;
  if (busReady) return Wire.setClock(clockHz);
  busReady = Wire.begin(SDA, SCL, clockHz);
  if (busReady) {
    Wire.setTimeOut(kI2cTimeoutMs);
    panel.begin(clockHz);
  }
  return busReady;
}

bool closeSharedBus() {
  panel.invalidateBus();
  busReady = false;
  busClosePending = !Wire.end();
  return !busClosePending;
}

void quiesceAcquisitionForShutdown() {
  flowStartupRetries = 0;
  volumeCapture.interrupt();
  flowSensor.stop();
  pressureSensor.stop();
}

void recordPressureSetupFailure(const char *operation, uint8_t address, char transfer, int status,
                                const char *outcome) {
  pressureSetupFailure = {pressureSetupFailure.count + 1, operation, address, transfer, status, outcome};
}

void restartSharedI2c(CommandReply &output) {
  const uint32_t started = millis();
  I2cRestartReport next;
  next.attempts = i2cRestart.attempts + 1;
  const uint32_t activeClock = busReady ? Wire.getClock() : 0;
  next.clockHz = activeClock ? activeClock : i2cClockHz(settings);
  next.flowRequested = measurementRequested && hasFlow(settings.mode) && flowPowerEnabled;
  next.pressureRequested = measurementRequested && hasPressure(settings.mode);

  quiesceAcquisitionForShutdown();
  // end() can release Wire's buffers even when controller deinit fails.
  // Retry through end() again before reopening an uncertain controller.
  if (!closeSharedBus()) {
    next.result = I2cRestartResult::CloseFailed;
  } else {
    pinMode(SDA, INPUT_PULLUP);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(100);
    next.sdaHigh = digitalRead(SDA) == HIGH;
    next.sclHigh = digitalRead(SCL) == HIGH;
    if (!configureBus(next.clockHz)) {
      next.result = I2cRestartResult::OpenFailed;
    } else {
      next.result = I2cRestartResult::Reopened;
      if (next.flowRequested) flowStartError = next.flowError = flowSensor.resumeAfterBusRestart(Wire);
      if (next.pressureRequested) {
        next.pressureError = pressureSensor.start(Wire, settings.pressureAddress, settings.pressureTransfer);
        if (next.pressureError != UUtzinger_ELVH::kOk) {
          recordPressureSetupFailure("Lir", settings.pressureAddress, settings.pressureTransfer,
                                     next.pressureError, "Pressure unavailable");
        }
      }
      next.gaugeReady = panel.hasGauge();
      next.displayReady = panel.hasDisplay();
      if (!next.gaugeReady) next.gaugeError = panel.lastGaugeError();
      if (!next.displayReady) next.displayError = panel.lastDisplayError();
    }
  }
  next.elapsedMs = millis() - started;
  i2cRestart = next;
  if (next.result != I2cRestartResult::Reopened) {
    output.diagnostic(LOG_LEVEL_ERROR, "I2C controller %s failed. Send i for status.",
                      next.result == I2cRestartResult::CloseFailed ? "close" : "reopen");
  } else if (next.flowError || next.pressureError || !next.gaugeReady || !next.displayReady ||
             !next.sdaHigh || !next.sclHigh) {
    output.diagnostic(LOG_LEVEL_WARN, "I2C reopened at %lu kHz with incomplete peripheral checks. Send i for status.",
                      static_cast<unsigned long>(next.clockHz / 1000));
  } else {
    output.diagnostic(LOG_LEVEL_INFO, "I2C reopened at %lu kHz. Send i for per-device results.",
                      static_cast<unsigned long>(next.clockHz / 1000));
  }
}

void setFlowSupply(bool on) {
  if (flowPowerEnabled == on) return;
  if (!on) {
    flowSensor.powerLost();
    flowStartupRetries = 0;
  }
  digitalWrite(kBoostEnable, on ? HIGH : LOW);
  flowPowerEnabled = on;
  if (on) delay(kBoostSettleMs);
}

void startPendingVolume() {
  if (settings.volumeEnabled && measurementRequested && hasFlow(settings.mode) && flowSensor.running() &&
      volumeCapture.state() != SpirometerVolume::State::Interrupted) {
    volumeCapture.start();
  }
}

void startFlowAcquisition() {
  if (!flowPowerEnabled) return;
  if (!busReady && !configureBus(i2cClockHz(settings))) return;
  flowStartError = flowSensor.start(Wire);
  if (flowStartError) {
    LOGW("SFM3300-D start failed (0x%04X). Send > to retry.", static_cast<unsigned>(flowStartError));
  }
  startPendingVolume();
}

void serviceFlowStartupRetry() {
  if (!flowStartupRetries) return;
  if (!measurementRequested || !hasFlow(settings.mode) || !flowPowerEnabled || !busReady || flowSensor.running()) {
    flowStartupRetries = 0;
    return;
  }
  const uint32_t now = millis();
  if (now - lastFlowStartupAttemptMs < kFlowStartupRetryMs) return;
  --flowStartupRetries;
  startFlowAcquisition();
  lastFlowStartupAttemptMs = millis();
  if (flowSensor.running()) {
    flowStartupRetries = 0;
    LOGI("SFM3300-D startup recovered.");
  }
}

void startPressureAcquisition() {
  if (!busReady && !configureBus(i2cClockHz(settings))) return;
  const auto pressureStartError = pressureSensor.start(Wire, settings.pressureAddress, settings.pressureTransfer);
  if (pressureStartError != UUtzinger_ELVH::kOk) {
    recordPressureSetupFailure("start", settings.pressureAddress, settings.pressureTransfer,
                               pressureStartError, "Pressure unavailable");
    LOGW("ELVH start failed (%d) at 0x%02X. Send > to retry.",
         pressureStartError, static_cast<unsigned>(settings.pressureAddress));
  }
}

void applyAcquisition(bool retryStale) {
  if (!measurementRequested || !hasFlow(settings.mode) || !flowPowerEnabled) {
    flowStartupRetries = 0;
    volumeCapture.interrupt();
    flowSensor.stop();
  } else if (!flowSensor.running() || (retryStale && !flowSensor.freshSample(micros()))) {
    volumeCapture.interrupt();
    if (flowSensor.running()) flowSensor.readIdentity(Wire);
    startFlowAcquisition();
  }
  startPendingVolume();

  if (!measurementRequested || !hasPressure(settings.mode)) {
    pressureSensor.stop();
  } else if (!pressureSensor.running() || (retryStale && !pressureSensor.freshSample(micros()))) {
    startPressureAcquisition();
  }
}

// ==================== Applying a profile to live devices ====================
// Apply the clock, sensor configuration, run state, and link settings with per-device fallback.
// ============================================================================

bool applyProfileClock(Settings &next) {
  const uint32_t requested = i2cClockHz(next);
  if ((busReady && Wire.getClock() == requested) || configureBus(requested)) return true;
  const bool defaultsApplied = next.fastI2c && configureBus(kStandardI2cHz);
  const uint32_t active = busReady ? Wire.getClock() : 0;
  if (active) next.fastI2c = active == kFastI2cHz;
  clockSetupFailure = {clockSetupFailure.count + 1, "profile", requested, active,
                       defaultsApplied ? "Factory clock applied" : active ? "Existing clock kept" : "I2C unavailable"};
  return false;
}

bool applyProfilePressure(Settings &next, bool run) {
  if (!run || !hasPressure(next.mode) || !busReady) {
    pressureSensor.stop();
    return true;
  }
  if (pressureSensor.running() && next.pressureAddress == settings.pressureAddress &&
      next.pressureTransfer == settings.pressureTransfer) return true;

  const auto pressureStartError = pressureSensor.start(Wire, next.pressureAddress, next.pressureTransfer);
  if (pressureStartError == UUtzinger_ELVH::kOk) return true;
  recordPressureSetupFailure("profile", next.pressureAddress, next.pressureTransfer,
                             pressureStartError, "Pressure unavailable");
  if (next.pressureAddress != kDefaultSettings.pressureAddress || next.pressureTransfer != kDefaultSettings.pressureTransfer) {
    pressureSetupFailure.factoryStatus =
        pressureSensor.start(Wire, kDefaultSettings.pressureAddress, kDefaultSettings.pressureTransfer);
    if (pressureSetupFailure.factoryStatus == UUtzinger_ELVH::kOk) {
      next.pressureAddress = kDefaultSettings.pressureAddress;
      next.pressureTransfer = kDefaultSettings.pressureTransfer;
      pressureSetupFailure.outcome = "Factory configuration applied";
      return false;
    }
  }
  // The ELVH driver probes with its inactive instance before changing the running device.
  if (pressureSensor.running()) {
    next.pressureAddress = settings.pressureAddress;
    next.pressureTransfer = settings.pressureTransfer;
    pressureSetupFailure.outcome = "Previous configuration kept";
  }
  return false;
}

void applyProfile(Settings next, CommandSource source, CommandReply &output) {
  const LinkSettings previous = settings.links;
  const bool run = measurementRequested && next.mode != MeasurementMode::Off;
  const bool clockApplied = applyProfileClock(next);
  const bool pressureApplied = applyProfilePressure(next, run);
  if (!panel.setContrast(next.oledContrast)) {
    next.oledContrast = kDefaultSettings.oledContrast;
    if (panel.setContrast(next.oledContrast)) {
      output.diagnostic(LOG_LEVEL_WARN, "OLED contrast failed. Factory contrast applied.");
    } else {
      next.oledContrast = settings.oledContrast;
      output.diagnostic(LOG_LEVEL_ERROR, "OLED contrast failed. Previous setting retained.");
    }
  }
  settings = next;
  if (!settings.volumeEnabled) volumeCapture.stop();
  measurementRequested = run;
  if (!run || !hasFlow(next.mode) || !flowPowerEnabled) {
    flowStartupRetries = 0;
    volumeCapture.interrupt();
    flowSensor.stop();
  } else if (busReady && !flowSensor.running()) {
    startFlowAcquisition();
  }
  startPendingVolume();
  if (!clockApplied || !pressureApplied ||
      (run && hasFlow(next.mode) && flowPowerEnabled && !flowSensor.running())) {
    output.diagnostic(LOG_LEVEL_WARN, "Profile applied with peripheral fallback or unavailability. See i.");
  }
  usbStatusTicks = bleStatusTicks = 0;
  applyLinkSettings(previous, source, output);
}

// =================== Command handlers and dispatch =========================
// Handlers are grouped by profile, link, reporting, pressure, acquisition, volume, and flow power.
// ============================================================================

bool parseInteger(const char *text, long minValue, long maxValue, long &value) {
  char *end = nullptr;
  errno = 0;
  const long parsed = strtol(text, &end, 10);
  if (end == text || *end != '\0' || errno == ERANGE || parsed < minValue || parsed > maxValue) return false;
  value = parsed;
  return true;
}

// --- Profile commands (P) ---

void handlePersistenceCommand(const char *command, CommandReply &output, CommandSource source) {
  if (strcmp(command, "Ps") == 0) {
    if (saveSettings(settings)) output.diagnostic(LOG_LEVEL_INFO, "Settings saved.");
    else output.diagnostic(LOG_LEVEL_ERROR, "Saving settings failed.");
  } else if (strcmp(command, "Pc") == 0) {
    if (clearSettings()) output.diagnostic(LOG_LEVEL_INFO, "Saved settings cleared.");
    else output.diagnostic(LOG_LEVEL_ERROR, "Clearing saved settings failed.");
  } else if (strcmp(command, "Pr") == 0) {
    applyProfile(kDefaultSettings, source, output);
    output.diagnostic(LOG_LEVEL_INFO, "Factory defaults applied in RAM. Use s to view.");
  } else if (strcmp(command, "Pd") == 0 || strcmp(command, "Pl") == 0) {
    Settings saved;
    const SettingsRead status = readSettings(saved);
    if (command[1] == 'd') {
      if (status == SettingsRead::Missing) output.println("[#] No saved settings.");
      else if (status == SettingsRead::Invalid) output.println("[#] Saved settings are invalid or unsupported.");
      else {
        output.println("[#] Saved settings.");
        printSettings(saved, output);
      }
    } else if (status == SettingsRead::Missing) {
      output.diagnostic(LOG_LEVEL_ERROR, "No saved settings to load.");
    } else if (status == SettingsRead::Invalid) {
      output.diagnostic(LOG_LEVEL_ERROR, "Saved settings are invalid or unsupported.");
    } else {
      applyProfile(saved, source, output);
      output.diagnostic(LOG_LEVEL_INFO, "Saved settings loaded. Use s to view.");
    }
  } else {
    output.diagnostic(LOG_LEVEL_ERROR, "Use Ps, Pl, Pd, Pc, or Pr.");
  }
}
// --- USB, BLE, and I2C link commands (L) ---

// Shared link commands stage a new device name until the next radio start.
// A change to the active BLE mode or its default power can restart the radio.
void handleLinkCommand(const char *command, CommandReply &output, CommandSource source);
void handleLinkCommand(const char *command, CommandReply &output, CommandSource source) {
  auto &link = settings.links;
  long value;
  if (strcmp(command, "Lss") == 0 || strcmp(command, "Lbs") == 0) {
    const bool usb = command[1] == 's';
    printTransportStatus(output, usb);
    if (usb) return;
    if (bleOn) {
      output.printf("[#] BLE active name '%s', mode %s.\n", activeBleName,
                    bleModeName(static_cast<uint8_t>(ble.getMode())));
      constexpr NimBLETxPowerType scopes[] = {PWR_ADV, PWR_SCAN, PWR_CONN};
      constexpr const char *labels[] = {"advertising", "scan", "connection default"};
      for (size_t i = 0; i < sizeof(scopes) / sizeof(scopes[0]); ++i) {
        const int power = NimBLEDevice::getPower(scopes[i]);
        if (power == 0xFF) output.printf("[#] BLE %s power unavailable.\n", labels[i]);
        else output.printf("[#] BLE %s power %d dBm.\n", labels[i], power);
      }
      output.printBleStats();
    }
  } else if (strcmp(command, "LB") == 0 || strcmp(command, "Lb") == 0) {
    link.bleEnabled = command[1] == 'B';
    if (bleChangePending || bleOn != static_cast<bool>(link.bleEnabled)) scheduleBleChange(source);
    output.diagnostic(LOG_LEVEL_INFO, "BLE %s selected. Save with Ps for boot.", link.bleEnabled ? "start" : "stop");
  } else if (strncmp(command, "Lbn", 3) == 0) {
    const char *name = command + 3;
    while (*name == ' ' || *name == '\t') ++name;
    if (!printableBleName(name)) {
      output.diagnostic(LOG_LEVEL_ERROR, "Use Lbn<name> with 1 to 21 printable ASCII characters.");
      return;
    }
    strlcpy(link.bleName, name, kBleNameMax + 1);
    if (strlen(name) > kBleNameMax) output.diagnostic(LOG_LEVEL_WARN, "BLE name shortened to '%s'.", link.bleName);
    output.diagnostic(LOG_LEVEL_INFO, "BLE name '%s' queued for the next radio start. Save with Ps.", link.bleName);
  } else if (strncmp(command, "Lbm", 3) == 0) {
    if (!parseInteger(command + 3, 0, 3, value)) {
      output.diagnostic(LOG_LEVEL_ERROR, "Use Lbm0 Fast, Lbm1 LowPower, Lbm2 LongRange, or Lbm3 Balanced.");
      return;
    }
    const bool restart = bleOn && static_cast<uint8_t>(ble.getMode()) != value;
    if (restart) rememberBleSettings();
    link.bleMode = static_cast<uint8_t>(value);
    if (restart) scheduleBleChange(source);
    output.diagnostic(LOG_LEVEL_INFO, "BLE mode %s. %s", bleModeName(link.bleMode), restart ? "BLE will restart." : "Save with Ps.");
  } else if (strncmp(command, "Lbp", 3) == 0) {
    if (strcmp(command, "Lbpd") == 0) {
      const bool restart = bleOn && activeBlePower != kBlePowerAuto;
      if (restart) rememberBleSettings();
      link.blePower = kBlePowerAuto;
      if (restart) scheduleBleChange(source);
      output.diagnostic(LOG_LEVEL_INFO, "BLE power set to mode default. %s", restart ? "BLE will restart." : "Save with Ps.");
    } else {
      if (!parseInteger(command + 3, kBlePowerMin, kBlePowerMax, value)) {
        output.diagnostic(LOG_LEVEL_ERROR, "Use Lbp<-24..9> in dBm or Lbpd for the mode default.");
        return;
      }
      if (bleOn && !applyBlePower(static_cast<int8_t>(value))) {
        output.diagnostic(LOG_LEVEL_ERROR, "Could not apply BLE transmit power. See Lbs for controller settings.");
        return;
      }
      link.blePower = static_cast<int8_t>(value);
      output.diagnostic(LOG_LEVEL_INFO, "BLE power requested %d dBm. Save with Ps.", link.blePower);
    }
  } else if (strncmp(command, "Lsu", 3) == 0 || strncmp(command, "Lbu", 3) == 0) {
    const bool usb = command[1] == 's';
    auto &estimate = usb ? settings.usbPayloadBps : settings.blePayloadBps;
    const char *name = usb ? "Lsu" : "Lbu";
    if (command[3] == '\0') {
      output.printf("[#] %s%lu estimated payload bytes/s.\n", name, static_cast<unsigned long>(estimate));
      return;
    }
    if (!parseInteger(command + 3, kMinPayloadBps, kMaxPayloadBps, value)) {
      output.diagnostic(LOG_LEVEL_ERROR, "Use %s with 500..4000000 bytes/s.", name);
      return;
    }
    estimate = static_cast<uint32_t>(value);
    output.diagnostic(LOG_LEVEL_INFO, "%s%lu estimated payload bytes/s. Save with Ps.", name, static_cast<unsigned long>(estimate));
  } else if (strncmp(command, "Lsa", 3) == 0 || strncmp(command, "Lba", 3) == 0) {
    const bool usb = command[1] == 's';
    auto &factor = usb ? settings.usbDecimation : settings.bleDecimation;
    auto &ticks = usb ? usbStatusTicks : bleStatusTicks;
    const char *name = usb ? "Lsa" : "Lba";
    if (command[3] == '\0') {
      output.printf("[#] %s%u\n", name, static_cast<unsigned>(factor));
      return;
    }
    if (!parseInteger(command + 3, 1, UINT8_MAX, value)) {
      output.diagnostic(LOG_LEVEL_ERROR, "Use %s<1..255> to set output decimation.", name);
      return;
    }
    if (factor != value) {
      factor = static_cast<uint8_t>(value);
      ticks = 0;
    }
    output.diagnostic(LOG_LEVEL_INFO, "%s%u. Save with Ps.", name, static_cast<unsigned>(factor));
  } else if (strcmp(command, "Lsr") == 0 || strcmp(command, "Lbr") == 0) {
    const bool usb = command[1] == 's';
    const char *name = usb ? "USB" : "BLE";
    const uint8_t factor = usb ? settings.usbDecimation : settings.bleDecimation;
    if (settings.mode == MeasurementMode::Off) {
      output.printf("[#] %s Spirometer CSV: 0 rows/s in Off.\n", name);
    } else {
      output.printf("[#] %s Spirometer CSV: nominal %.3f rows/s with fresh sensor data.\r\n",
                    name, 1000.0 / kSensorOutputIntervalMs / factor);
    }
  } else if (strncmp(command, "Ls", 2) == 0) {
    if (!parseInteger(command + 2, kMinSerialBaud, kMaxSerialBaud, value)) {
      output.diagnostic(LOG_LEVEL_ERROR, "Use Ls<baud>, 9600 to 2000000.");
      return;
    }
    settings.hostSerialBaud = static_cast<uint32_t>(value);
    output.diagnostic(LOG_LEVEL_INFO, "Host serial set to %lu baud for boot. Save with Ps.",
                  static_cast<unsigned long>(settings.hostSerialBaud));
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    output.diagnostic(LOG_LEVEL_INFO, "Native USB CDC ignores the baud setting.");
#else
    output.diagnostic(LOG_LEVEL_INFO, "Reboot with x after saving, then reconnect at the new baud rate.");
#endif
  } else if (strcmp(command, "Lir") == 0) {
    restartSharedI2c(output);
  } else if (strcmp(command, "Li") == 0 || strcmp(command, "LI") == 0) {
    const bool fast = command[1] == 'I';
    const uint32_t clockHz = fast ? kFastI2cHz : kStandardI2cHz;
    const uint32_t previousClock = busReady ? Wire.getClock() : 0;
    if (!configureBus(clockHz)) {
      const bool restoreFailed = previousClock && Wire.getClock() != previousClock && !configureBus(previousClock);
      const uint32_t active = busReady ? Wire.getClock() : 0;
      clockSetupFailure = {clockSetupFailure.count + 1, command[1] == 'I' ? "LI" : "Li", clockHz, active,
                           restoreFailed ? "Restore failed" : active ? "Previous clock kept" : "I2C unavailable"};
      output.diagnostic(LOG_LEVEL_ERROR, "I2C clock change failed. Send i for status.");
      return;
    }
    settings.fastI2c = fast;
    output.diagnostic(LOG_LEVEL_INFO, "I2C clock set to %lu kHz. Save with Ps.", static_cast<unsigned long>(clockHz / 1000));
  } else {
    output.diagnostic(LOG_LEVEL_ERROR, "Unknown link command. Send ? for help.");
  }
}

// --- Telemetry reporting commands (z) ---

void handleDataCommand(const char *command, CommandReply &output) {
  auto &mask = settings.links.dataLinks;
  if (command[1] != '\0' && command[2] != '\0') {
    output.diagnostic(LOG_LEVEL_ERROR, "Use z, zs/zS for USB, zb/zB for BLE or za/zA for both.");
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
      output.diagnostic(LOG_LEVEL_ERROR, "Use z, zs/zS for USB, zb/zB for BLE or za/zA for both.");
      return;
  }
  if (mask == 0) dataReporting = false;
  output.diagnostic(LOG_LEVEL_INFO, "Data reporting %s. USB %s, BLE %s.", dataReporting ? "on" : "off",
                usbDataEnabled() ? "on" : "off",
                dataReporting && (mask & kDataBle) ? "on" : "off");
}


// --- Pressure reading and configuration commands (Q) ---

void handlePressureCommand(const char *command, CommandReply &output) {
  if (command[1] == '\0') {
    printPressureReading(output);
    return;
  }
  if (strcmp(command, "Qs") == 0) {
    printPressureStatus(output);
    return;
  }
  if (strcmp(command, "Qz") == 0) {
    if (pressureSensor.startTare(micros())) {
      output.diagnostic(LOG_LEVEL_INFO, "Collecting %u pressure samples for tare. Keep both ports at equal pressure. See Qs.",
                        static_cast<unsigned>(SpirometerPressure::kTareSamples));
    } else {
      output.diagnostic(LOG_LEVEL_ERROR, "Pressure tare needs a fresh reading in m1 or m3.");
    }
    return;
  }
  if (strcmp(command, "Qz0") == 0) {
    pressureSensor.clearTare();
    output.diagnostic(LOG_LEVEL_INFO, "Pressure tare cleared.");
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
      output.diagnostic(LOG_LEVEL_ERROR, "Use Qa<address> with 0x28, 0x38, 0x48, 0x58, 0x68, or 0x78 (7-bit).");
      return;
    }
    address = static_cast<uint8_t>(parsed);
  } else if (command[1] == 't') {
    if (!SpirometerPressure::validTransfer(*value) || value[1] != '\0') {
      output.diagnostic(LOG_LEVEL_ERROR, "Use QtA, QtB, QtC, or QtD. Match the sensor's ordering code.");
      return;
    }
    transfer = *value;
  } else {
    output.diagnostic(LOG_LEVEL_ERROR, "Use Q, Qs, Qz, Qz0, Qa<address>, or Qt<A-D>.");
    return;
  }

  const bool applyLive = measurementRequested && hasPressure(settings.mode);
  if (applyLive) {
    if (!busReady && !configureBus(i2cClockHz(settings))) {
      output.diagnostic(LOG_LEVEL_ERROR, "Pressure settings unchanged. I2C setup failed.");
      return;
    }
    const int8_t status = pressureSensor.start(Wire, address, transfer);
    if (status != UUtzinger_ELVH::kOk) {
      recordPressureSetupFailure(command[1] == 'a' ? "Qa" : "Qt", address, transfer, status,
                                 "Previous configuration kept");
      output.diagnostic(LOG_LEVEL_ERROR, "ELVH probe at 0x%02X failed (%d). Previous pressure settings kept.",
                    static_cast<unsigned>(address), status);
      return;
    }
  }

  settings.pressureAddress = address;
  settings.pressureTransfer = transfer;
  output.diagnostic(LOG_LEVEL_INFO, "ELVH Qa0x%02X Qt%c %s. Save with Ps.",
                    static_cast<unsigned>(address), transfer, applyLive ? "applied" : "staged for next start");
}

// --- Acquisition and measurement mode commands (A, m, >, <, .) ---

void printAcquisitionStatus(Print &output) {
  output.printf("[#] Mode m%u %s. Acquisition %s. Flow %s. Pressure %s. Autostart A%u.\r\n",
                static_cast<unsigned>(settings.mode), measurementModeName(settings.mode),
                measurementRequested ? "requested" : "stopped",
                flowState(), pressureState(), static_cast<unsigned>(settings.autostart));
}

void handleAcquisitionCommand(const char *command, CommandReply &output) {
  if (strcmp(command, "A0") == 0 || strcmp(command, "A1") == 0) {
    settings.autostart = command[1] == '1';
    output.diagnostic(LOG_LEVEL_INFO, "Autostart A%u. Save with Ps for next boot.", static_cast<unsigned>(settings.autostart));
    return;
  }
  if (settings.mode == MeasurementMode::Off && (*command == '>' || *command == '.')) {
    output.diagnostic(LOG_LEVEL_ERROR, "Select m1, m2, or m3 before starting acquisition.");
    return;
  }
  if (strcmp(command, ">") == 0) measurementRequested = true;
  else if (strcmp(command, "<") == 0) measurementRequested = false;
  else if (strcmp(command, ".") == 0) measurementRequested = !measurementRequested;
  else if (strcmp(command, "A") != 0) {
    output.diagnostic(LOG_LEVEL_ERROR, "Use A, A0, A1, >, < or .");
    return;
  }
  if (*command != 'A') {
    usbStatusTicks = bleStatusTicks = 0;
    applyAcquisition(true);
    if (measurementRequested && ((hasFlow(settings.mode) && flowPowerEnabled && !flowSensor.running()) ||
                                 (hasPressure(settings.mode) && !pressureSensor.running()))) {
      output.diagnostic(LOG_LEVEL_WARN, "Some requested sensors are unavailable. See i.");
    } else {
      output.diagnostic(LOG_LEVEL_INFO, "Acquisition %s.", measurementRequested ? "requested" : "stopped");
    }
    return;
  }
  printAcquisitionStatus(output);
}

void handleModeCommand(const char *command, CommandReply &output) {
  if (command[1] != '\0') {
    if (command[1] < '0' || command[1] > '3' || command[2] != '\0') {
      output.diagnostic(LOG_LEVEL_ERROR, "Use m0 for Off, m1 for pressure, m2 for flow, or m3 for both.");
      return;
    }
    const auto mode = static_cast<MeasurementMode>(command[1] - '0');
    settings.mode = mode;
    measurementRequested = mode != MeasurementMode::Off;
    usbStatusTicks = bleStatusTicks = 0;
    applyAcquisition(false);
    if (mode == MeasurementMode::Flow && !flowSensor.running()) {
      output.diagnostic(LOG_LEVEL_ERROR, "Mode m2 selected. Flow unavailable. See i.");
      return;
    }
    if (mode == MeasurementMode::Pressure && !pressureSensor.running()) {
      output.diagnostic(LOG_LEVEL_ERROR, "Mode m1 selected. Pressure unavailable. See i.");
      return;
    }
    if (mode == MeasurementMode::Combined && (!flowSensor.running() || !pressureSensor.running())) {
      output.diagnostic(LOG_LEVEL_WARN, "Mode m3 selected with unavailable sensors. See i.");
      return;
    }
    output.diagnostic(LOG_LEVEL_INFO, "Mode m%u %s. Acquisition %s.", static_cast<unsigned>(mode),
                      measurementModeName(mode), measurementRequested ? "requested" : "stopped");
    return;
  }
  printAcquisitionStatus(output);
}

// --- Volume capture and correction commands (V) ---

void handleVolumeCommand(const char *command, CommandReply &output) {
  if (strcmp(command, "V") == 0) {
    printVolumeStatus(output);
    return;
  }
  if (strcmp(command, "Vc") == 0) {
    output.printf("[#] Volume correction factor Vc%.9g.\n", settings.volumeFactor);
    return;
  }
  if (strcmp(command, "VS") == 0) {
    if (!hasFlow(settings.mode)) {
      output.diagnostic(LOG_LEVEL_ERROR, "Volume needs flow. Select m2 or m3 first.");
      return;
    }
    if (!flowPowerEnabled) {
      output.diagnostic(LOG_LEVEL_ERROR, "Volume needs flow power. Send B1 first.");
      return;
    }
    if (!flowSensor.running()) startFlowAcquisition();
    if (!flowSensor.running()) {
      output.diagnostic(LOG_LEVEL_ERROR, "Volume start failed. Flow sensor unavailable. Send i for status.");
      return;
    }
    measurementRequested = true;
    applyAcquisition(false);
    settings.volumeEnabled = 1;
    volumeCapture.start();
  } else if (strcmp(command, "Vs") == 0) {
    volumeCapture.checkGap(micros());
    settings.volumeEnabled = 0;
    volumeCapture.stop();
  } else if (strcmp(command, "Vz") == 0) {
    volumeCapture.clear();
  } else if (strncmp(command, "Vc", 2) == 0) {
    const char *value = command + 2;
    char *end = nullptr;
    errno = 0;
    const float factor = strtof(value, &end);
    if (end == value || *end != '\0' || errno == ERANGE || !std::isfinite(factor) || factor <= 0) {
      output.diagnostic(LOG_LEVEL_ERROR, "Use Vc<positive calibration factor>, for example Vc1.02.");
      return;
    }
    settings.volumeFactor = factor;
  } else {
    output.diagnostic(LOG_LEVEL_ERROR, "Use V, VS to start, Vs to stop, Vz to zero, or Vc to show or set correction.");
    return;
  }
  output.diagnostic(LOG_LEVEL_INFO, "Volume %s. Correction factor Vc%.9g.", volumeStateName(), settings.volumeFactor);
}

// --- Flow supply commands (B) ---

void handleFlowPowerCommand(const char *command, CommandReply &output) {
  if (strcmp(command, "B0") == 0) {
    volumeCapture.interrupt();
    flowStartError = NoError;
    setFlowSupply(false);
  } else if (strcmp(command, "B1") == 0 && !flowPowerEnabled) {
    setFlowSupply(true);
    if (measurementRequested && hasFlow(settings.mode)) {
      startFlowAcquisition();
      if (!flowSensor.running()) {
        output.diagnostic(LOG_LEVEL_WARN, "D12 flow supply on. SFM3300-D start failed. See i.");
        return;
      }
    }
  } else if (strcmp(command, "B") != 0 && strcmp(command, "B0") != 0 && strcmp(command, "B1") != 0) {
    output.diagnostic(LOG_LEVEL_ERROR, "Use B for flow power status, B0 for off, or B1 for on.");
    return;
  }
  if (command[1] == '\0') output.printf("[#] D12 flow supply %s. Flow %s.\n", flowPowerEnabled ? "on" : "off", flowState());
  else output.diagnostic(LOG_LEVEL_INFO, "D12 flow supply %s.", flowPowerEnabled ? "on" : "off");
}

// --- OLED power and contrast commands (O, o, Oc) ---

void handleDisplayCommand(const char *command, CommandReply &output) {
  if (strcmp(command, "O") == 0 || strcmp(command, "o") == 0) {
    const bool on = *command == 'O';
    if (panel.setDisplayPower(on)) {
      output.diagnostic(LOG_LEVEL_INFO, "OLED %s.", on ? "on" : "off");
    } else if (!panel.hasDisplay()) {
      output.diagnostic(LOG_LEVEL_WARN, "OLED unavailable. Requested %s; use Lir to retry.", on ? "on" : "off");
    } else {
      output.diagnostic(LOG_LEVEL_ERROR, "OLED power change failed. See i.");
    }
    return;
  }
  if (strcmp(command, "Oc") == 0) {
    output.printf("[#] OLED contrast Oc%u.\n", static_cast<unsigned>(settings.oledContrast));
    return;
  }
  long contrast;
  if (strncmp(command, "Oc", 2) != 0 || !parseInteger(command + 2, 0, UINT8_MAX, contrast)) {
    output.diagnostic(LOG_LEVEL_ERROR, "Use O, o, Oc, or Oc<0..255>.");
    return;
  }
  if (!panel.setContrast(static_cast<uint8_t>(contrast))) {
    output.diagnostic(LOG_LEVEL_ERROR, "OLED contrast change failed. See i.");
    return;
  }
  settings.oledContrast = static_cast<uint8_t>(contrast);
  output.diagnostic(LOG_LEVEL_INFO, "OLED contrast Oc%u %s. Save with Ps.", static_cast<unsigned>(settings.oledContrast),
                    panel.displayOn() ? "applied" : "staged");
}

// --- Command dispatch ---

void processCommand(const char *input, CommandReply &output, CommandSource source);
void processCommand(const char *input, CommandReply &output, CommandSource source) {
  while (*input == ' ' || *input == '\t') ++input;
  if (*input == '\0') return;

  if (input[1] == '\0') {
    switch (*input) {
      case '?': printHelp(output); return;
      case 'H': printTelemetryHeaders(output); return;
      case 'l': output.printf("[#] Log level l%u.\n", static_cast<unsigned>(settings.links.logLevel)); return;
      case 'i': printSystemInfo(output); return;
      case 's':
        output.printf("[#] Acquisition %s. Telemetry %s.\r\n",
                      measurementRequested ? "requested" : "stopped", dataReporting ? "on" : "off");
        printSettings(settings, output);
        return;
      case '>':
      case '<':
      case '.': handleAcquisitionCommand(input, output); return;
      case 'x':
        volumeCapture.interrupt();
        dataReporting = false;
        rebootPending = true;
        rebootRequestedMs = millis();
        if (bleOn || bleChangePending) scheduleBleChange(source);
        output.diagnostic(LOG_LEVEL_INFO, "Rebooting.");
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
    case 'O':
    case 'o': handleDisplayCommand(input, output); return;
    case 'l': {
      long level;
      if (parseInteger(input + 1, 0, LOG_LEVEL_NONE, level)) {
        settings.links.logLevel = static_cast<uint8_t>(level);
        logSetLevel(settings.links.logLevel);
        output.diagnostic(LOG_LEVEL_INFO, "Log level %u. Save with Ps.", static_cast<unsigned>(settings.links.logLevel));
      } else {
        output.diagnostic(LOG_LEVEL_ERROR, "Use l<0..5> for debug through none.");
      }
      return;
    }
    default: output.diagnostic(LOG_LEVEL_ERROR, "Unknown command. Send ? for help.");
  }
}

// ===== Reading commands from USB and BLE =====

// A separate reader retains partial lines on each link. Reserve room for
// the whole reply before reading commands from that link.
void serviceCommands(Stream &stream, CommandReader &reader, OutputQueue &queue, CommandSource source);
void serviceCommands(Stream &stream, CommandReader &reader, OutputQueue &queue, CommandSource source) {
  if (outputRoom(queue) < kReplyBytes) return;
  char line[kCommandBufferSize];
  auto result = CommandReader::Result::Pending;
  if (source == CommandSource::Ble) {
    portENTER_CRITICAL(&bleInputLock);
    if (bleSessionReady()) {
      result = reader.pollResult(stream, line, sizeof(line), kCommandBytesPerPass);
    }
    portEXIT_CRITICAL(&bleInputLock);
  } else {
    result = reader.pollResult(stream, line, sizeof(line), kCommandBytesPerPass);
  }
  if (result == CommandReader::Result::Pending) return;
  // A BLE peer can change while the reader is consuming its RX ring.
  if (source == CommandSource::Ble && !bleSessionReady()) return;

  commandReply.clear();
  if (result == CommandReader::Result::Rejected) {
    commandReply.diagnostic(LOG_LEVEL_ERROR, "Invalid or oversized command. Send ? for help.");
  } else {
    size_t length = strlen(line);
    while (length > 0 && (line[length - 1] == ' ' || line[length - 1] == '\t')) {
      --length;
    }
    if (length == 0) return;
    line[length] = '\0';
    processCommand(line, commandReply, source);
  }
  commandReply.enqueue(queue, source == CommandSource::Usb ? usbReplyLosses : bleReplyLosses);
}

// ===== USB detach detection and bounded output writes =====
// An attached USB reader can pause. USB and BLE keep unsent bytes queued for a later pass.

void resetUsbSession() {
  usbOutput.clear();
  usbReader.reset();
  usbStatusTicks = 0;
  firmwareDiagnostics.clear();
  bleDiagnostics.clear();
  usbSessionSeen = usbDetachPending = false;
  ++usbQueueResets;
}

void refreshUsbSession() {
  usbHostReady = Serial;
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#if ARDUINO_USB_MODE
  usbBusPresent = usbHostReady || Serial.isPlugged();
#else
  // TinyUSB keeps the device mounted when the terminal releases DTR.
  usbBusPresent = usbHostReady || static_cast<bool>(USB);
  const uint32_t mount = usbMountGeneration.load(std::memory_order_relaxed);
  if (mount != handledUsbMount) {
    handledUsbMount = mount;
    // On battery power the core can stay mounted across a cable removal.
    // The next enumeration still marks a new host session.
    if (usbSessionSeen) resetUsbSession();
  }
  // Do not open the first session ahead of its queued mount event.
  if (!mount && !usbMountedAtSetup) return;
#endif
#else
  usbBusPresent = usbHostReady;
#endif
  if (usbBusPresent) {
    usbDetachPending = false;
    usbSessionSeen = true;
    return;
  }
  if (!usbSessionSeen) return;
  const uint32_t now = millis();
  if (!usbDetachPending) {
    usbDetachPending = true;
    usbDetachAtMs = now;
  }
  if (now - usbDetachAtMs < kUsbDetachMs) return;
  resetUsbSession();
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
  usbBytesAccepted += sent;
}

// Hand off only as many BLE bytes as the library can accept without waiting.
void drainBleOutput() {
  if (!bleOn) return;
  if (bleSessionChanges.load() != handledBleSessionChanges) return;
  ble.update();
  if (!bleSessionReady() || !ble.writeReady()) return;
  char chunk[kWriteBytesPerPass];
  const size_t pending = bleOutput.peek(chunk, min(ble.writeAvailable(), sizeof(chunk)));
  if (pending != 0) {
    const size_t sent = ble.writeNonBlocking(reinterpret_cast<const uint8_t *>(chunk), pending);
    bleOutput.consume(sent);
    bleBytesAccepted += sent;
    if (sent) bleSessionWrote = true;
  }
}

// ===== Front panel state and display pages =====
// Build display text from cached readings. SpirometerPanel owns OLED and battery gauge transactions.

bool buttonRawPressed = false;
bool buttonPressed = false;
bool ignoreButtonRelease = false;
uint32_t buttonChangedMs = 0;
uint32_t buttonPressedMs = 0;
enum class PanelPage { Status, Measurement, Battery };
PanelPage panelPage = PanelPage::Status;
bool panelTextDirty = true;
uint32_t panelRefreshMs = 0;

void refreshPanelText(uint32_t now) {
  SpirometerPanelFrame frame{};
  auto &lines = frame.lines;
  const auto &battery = panel.battery();
  if (sleepPending) {
    snprintf(lines[0], sizeof(lines[0]), "Going to sleep");
    snprintf(lines[1], sizeof(lines[1]), "Press D9 to wake");
  } else if (buttonPressed && buttonRawPressed && !ignoreButtonRelease &&
             now - buttonPressedMs >= kSleepHoldMs) {
    snprintf(lines[0], sizeof(lines[0]), "Release button");
    snprintf(lines[1], sizeof(lines[1]), "to go to sleep");
  } else if (panelPage == PanelPage::Status) {
    const uint32_t nowUs = micros();
    const bool flowExpected = hasFlow(settings.mode) && flowPowerEnabled && measurementRequested;
    const bool pressureExpected = hasPressure(settings.mode) && measurementRequested;
    const auto* flow = flowExpected ? flowSensor.freshSample(nowUs) : nullptr;
    const auto* pressure = pressureExpected ? pressureSensor.freshSample(nowUs) : nullptr;
    const bool flowFault = flowExpected && (!flowSensor.running() || flowSensor.readBackoff());
    const bool pressureFault = pressureExpected && (!pressureSensor.running() || pressureSensor.readBackoff());
    const bool flowStale = flowExpected && !flow && flowSensor.stats().samples;
    const bool pressureStale = pressureExpected && !pressure && pressureSensor.stats().samples;
    const char* run = settings.mode == MeasurementMode::Off ? "OFF" : !measurementRequested ? "PAUSE" :
                      flow || pressure ? "RUN" : flowFault || pressureFault ? "ERR" :
                      flowStale || pressureStale ? "STALE" : "WAIT";
    char mode[8];
    snprintf(mode, sizeof mode, "m%u", static_cast<unsigned>(settings.mode));
    MediBrickPanel::statusHeader(lines[0], mode, run, battery.valid, battery.percent);
    MediBrickPanel::statusLinks(lines[1], usbHostReady, bleSessionReady() ? "LINK" : bleOn ? ble.isConnected() ? "CONN" : "ADV" : "OFF");
    snprintf(lines[2], sizeof lines[2], "Flow %s P %s",
             !flowExpected ? "OFF" : flowFault ? "ERR" : flow ? "RUN" : flowStale ? "STALE" : "WAIT",
             !pressureExpected ? "OFF" : pressureFault ? "ERR" : pressure ? "RUN" : pressureStale ? "STALE" : "WAIT");
    if (battery.valid && battery.percent < 10.0f) snprintf(lines[3], sizeof lines[3], "LOW BAT");
    else if (flow) snprintf(lines[3], sizeof lines[3], "Flow %+7.1f slm", flow->slm);
    else if (pressure) snprintf(lines[3], sizeof lines[3], "P %+8.1f mbar", pressureSensor.pressureMbar(*pressure));
    else if (hasFlow(settings.mode) && !flowPowerEnabled) snprintf(lines[3], sizeof lines[3], "Flow power off");
    else snprintf(lines[3], sizeof lines[3], "CSV %s", dataReporting ? "ON" : "OFF");
  } else if (panelPage == PanelPage::Battery) {
    panel.showBattery();
    return;
  } else if (hasFlow(settings.mode) && (settings.volumeEnabled || volumeCapture.state() != SpirometerVolume::State::Idle)) {
    const auto volume = volumeCapture.liters(settings.volumeFactor);
    snprintf(lines[0], sizeof(lines[0]), "Volume %s", volumeStateName());
    snprintf(lines[1], sizeof(lines[1]), "Vol   %9.3g L", volume.current);
    if (volume.hasBreath) snprintf(lines[2], sizeof(lines[2]), "Tidal %9.3g L", volume.tidal);
  } else {
    snprintf(lines[0], sizeof(lines[0]), "m%u %s", static_cast<unsigned>(settings.mode), measurementModeName(settings.mode));
    const auto *flow = flowSensor.freshSample(micros());
    if (flow) {
      snprintf(lines[1], sizeof(lines[1]), "Flow     %+6.1f slm", flow->slm);
    } else {
      snprintf(lines[1], sizeof(lines[1]), "Flow %s",
               !hasFlow(settings.mode) || !flowPowerEnabled ? "OFF" :
               !measurementRequested ? "PAUSED" : !flowSensor.running() ? "UNAVAILABLE" :
               flowSensor.stats().samples ? "STALE" : "WAIT");
    }
    const auto *pressure = pressureSensor.freshSample(micros());
    if (pressure) {
      snprintf(lines[2], sizeof(lines[2]), "Pressure %+6.1f mbar", pressureSensor.pressureMbar(*pressure));
    } else {
      snprintf(lines[2], sizeof(lines[2]), "Pressure %s",
               !hasPressure(settings.mode) ? "OFF" : !measurementRequested ? "PAUSED" :
               !pressureSensor.running() ? "UNAVAILABLE" : pressureSensor.stats().samples ? "STALE" : "WAIT");
    }
    const char *link = bleSubscribed ? "LINK" : bleOn ? "READY" : "OFF";
    if (battery.valid) {
      snprintf(lines[3], sizeof(lines[3]), "BAT %3.0f%%  BLE %s", battery.percent, link);
    } else {
      snprintf(lines[3], sizeof(lines[3]), "BAT --  BLE %s", link);
    }
  }
  panel.show(frame);
}

void servicePanel(uint32_t now) {
  if (!busReady) return;
  if (panelTextDirty || now - panelRefreshMs >= kPanelRefreshMs) {
    panelTextDirty = false;
    panelRefreshMs = now;
    refreshPanelText(now);
  }
  const bool captureActive = volumeCapture.state() == SpirometerVolume::State::Measuring;
  panel.service(now, settings.fastI2c, captureActive);
}

// Observe sustained read failures without logging in the sensor polling paths.
struct SensorReadNotice {
  bool reported = false;
  bool warnedBefore = false;
  uint32_t lastWarningMs = 0;

  void update(uint32_t now, const char *name, bool running, bool backoff, bool fresh, int status) {
    constexpr uint32_t kWarningIntervalMs = 5000;
    if (!running) {
      reported = false;
      return;
    }
    if (backoff && !reported && logGetLevel() <= LOG_LEVEL_WARN &&
        (!warnedBefore || now - lastWarningMs >= kWarningIntervalMs)) {
      LOGW("%s read failures. Retrying at reduced rate (status %d).", name, status);
      reported = warnedBefore = true;
      lastWarningMs = now;
    } else if (reported && !backoff && fresh) {
      LOGI("%s valid readings resumed.", name);
      reported = false;
    }
  }
};

void serviceSensorReadNotices(uint32_t now) {
  static uint32_t lastCheckMs = 0;
  static SensorReadNotice flowNotice, pressureNotice;
  if (now - lastCheckMs < 250) return;
  lastCheckMs = now;
  const uint32_t nowUs = micros();
  flowNotice.update(now, "SFM3300-D", flowSensor.running(), flowSensor.readBackoff(),
                    flowSensor.freshSample(nowUs), flowSensor.stats().lastReadError);
  pressureNotice.update(now, "ELVH", pressureSensor.running(), pressureSensor.readBackoff(),
                        pressureSensor.freshSample(nowUs), pressureSensor.stats().lastError);
}

// ===== D9 button handling and deep sleep =====
// Manage the wake pin, flow supply hold, shutdown requests, and recovery if sleep is canceled.

void releaseSleepPin(gpio_num_t pin) {
  rtc_gpio_hold_dis(pin);
  rtc_gpio_deinit(pin);
}

void restorePowerEnable(gpio_num_t pin, bool enabled) {
  // Set the digital latch before switching the held RTC pin back to GPIO.
  gpio_set_level(pin, enabled);
  releaseSleepPin(pin);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, enabled ? HIGH : LOW);
}

void restoreWakeButton() {
  rtc_gpio_deinit(kWakeButton);
  pinMode(kWakeButton, INPUT_PULLUP);
}

void restorePeripheralPins() {
  releaseSleepPin(static_cast<gpio_num_t>(SDA));
  releaseSleepPin(static_cast<gpio_num_t>(SCL));
  restorePowerEnable(kBoostEnable, flowPowerEnabled);
  restorePowerEnable(static_cast<gpio_num_t>(PIN_I2C_POWER), true);
  restorePowerEnable(static_cast<gpio_num_t>(NEOPIXEL_POWER), true);
  delay(flowPowerEnabled ? std::max(kStemmaSettleMs, kBoostSettleMs) : kStemmaSettleMs);
}

void requestSleep() {
  volumeCapture.interrupt();
  sleepPending = true;
  panelTextDirty = true;
  sleepRequestedMs = millis();
  reportingBeforeSleep = dataReporting;
  dataReporting = false;
  if (bleOn || bleChangePending) scheduleBleChange(CommandSource::Usb);
  constexpr char message[] = "# Entering deep sleep. Press D9 to wake.\r\n";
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
    else {
      switch (panelPage) {
        case PanelPage::Status: panelPage = PanelPage::Measurement; break;
        case PanelPage::Measurement: panelPage = PanelPage::Battery; break;
        case PanelPage::Battery: panelPage = PanelPage::Status; break;
      }
    }
  }
}

bool armWakeButton() {
  return rtc_gpio_init(kWakeButton) == ESP_OK &&
         rtc_gpio_set_direction(kWakeButton, RTC_GPIO_MODE_INPUT_ONLY) == ESP_OK &&
         rtc_gpio_pullup_en(kWakeButton) == ESP_OK &&
         rtc_gpio_pulldown_dis(kWakeButton) == ESP_OK &&
         esp_sleep_enable_ext0_wakeup(kWakeButton, 0) == ESP_OK;
}

bool holdPowerOff(gpio_num_t pin) {
  return rtc_gpio_init(pin) == ESP_OK &&
         rtc_gpio_set_level(pin, 0) == ESP_OK &&
         rtc_gpio_set_direction(pin, RTC_GPIO_MODE_OUTPUT_ONLY) == ESP_OK &&
         rtc_gpio_hold_en(pin) == ESP_OK;
}

bool preparePeripheralSleep() {
  quiesceAcquisitionForShutdown();
  sleepReport.oledPresent = panel.hasDisplay();
  sleepReport.gaugePresent = panel.hasGauge();
  sleepReport.gaugeConfigRead = panel.readGaugeHibernateConfig(sleepReport.gaugeHibernate);
  sleepReport.oledOff = panel.prepareDisplaySleep();
  sleepReport.busClosed = closeSharedBus();
  if (!sleepReport.busClosed) return false;

  sleepReport.busIsolated = rtc_gpio_isolate(static_cast<gpio_num_t>(SDA)) == ESP_OK &&
                            rtc_gpio_isolate(static_cast<gpio_num_t>(SCL)) == ESP_OK;
  if (!sleepReport.busIsolated) return false;
  sleepReport.boostHeldOff = holdPowerOff(kBoostEnable);
  flowSensor.powerLost();
  sleepReport.stemmaHeldOff = holdPowerOff(static_cast<gpio_num_t>(PIN_I2C_POWER));
  sleepReport.neopixelHeldOff = holdPowerOff(static_cast<gpio_num_t>(NEOPIXEL_POWER));
  return sleepReport.boostHeldOff && sleepReport.stemmaHeldOff && sleepReport.neopixelHeldOff;
}

void serviceSleepShutdown() {
  if (!sleepPending || bleOn || bleChangePending || millis() - sleepRequestedMs < kSleepNoticeMs) return;
  if (usbHostReady && usbOutput.available() && millis() - sleepRequestedMs < kBleReplyDrainMs) return;
  sleepPending = false;
  panelTextDirty = true;
  sleepReport = {};
  if (bleShutdownIncomplete) {
    dataReporting = reportingBeforeSleep;
    LOGE("Sleep cancelled because BLE host shutdown is incomplete. Use x to reboot.");
    return;
  }

  sleepReport.attempted = true;
  const uint32_t activeClock = busReady ? Wire.getClock() : 0;
  const bool armed = digitalRead(kWakeButton) == HIGH && armWakeButton();
  const bool prepare = armed && rtc_gpio_get_level(kWakeButton) != 0;
  const bool ready = prepare && preparePeripheralSleep();
  if (ready && rtc_gpio_get_level(kWakeButton) != 0) {
    esp_deep_sleep_try_to_start();
  }

  // A rejected sleep returns here. Restore pin muxes before reopening Wire.
  sleepReport.cancelled = true;
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
  restoreWakeButton();
  if (digitalRead(kWakeButton) == LOW) {
    buttonRawPressed = buttonPressed = true;
    buttonChangedMs = millis();
    ignoreButtonRelease = true;
  }
  if (prepare) {
    if (sleepReport.busClosed) restorePeripheralPins();
    if ((!busClosePending || closeSharedBus()) &&
        configureBus(activeClock ? activeClock : i2cClockHz(settings))) {
      applyAcquisition(false);
      if (flowPowerEnabled && hasFlow(settings.mode) && !measurementRequested &&
          !flowSensor.identity().attempted) flowSensor.readIdentity(Wire);
    } else LOGE("I2C restoration after cancelled sleep failed. Send Lir to retry.");
  }
  dataReporting = reportingBeforeSleep;
  if (settings.links.bleEnabled) scheduleBleChange(CommandSource::Usb);
  LOGE("Sleep cancelled. Could not enter deep sleep.");
}

// ===== Startup and optional bench pause =====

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

void sampleBatteryBeforeAcquisition() {
  if (panel.hasGauge()) {
    const uint32_t started = millis();
    const uint32_t previousErrors = panel.batteryErrors();
    while (!panel.battery().valid && panel.batteryErrors() == previousErrors &&
           millis() - started < kInitialBatteryWaitMs) {
      panel.service(millis(), settings.fastI2c);
      if (!panel.battery().valid) delay(1);
    }
  }
  const auto &reading = panel.battery();
  if (reading.valid) bootReport.initialBatteryMv = static_cast<uint16_t>(std::lround(reading.voltage * 1000));
  bootReport.batteryStartup = SpirometerBatteryPolicy::startup(
      kBoardPowerSource, {bootReport.initialBatteryMv, reading.updatedMs, reading.valid}, millis(), false).action;
}

void setup() {
  bootReport.wokeFromButton = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0;
  if (!bootReport.wokeFromButton) sleepReport = {};
  restoreWakeButton();
  buttonRawPressed = buttonPressed = digitalRead(kWakeButton) == LOW;
  ignoreButtonRelease = buttonPressed;
  buttonChangedMs = millis();

  Settings saved;
  bootReport.settingsSource = readSettings(saved);
  if (bootReport.settingsSource == SettingsRead::Loaded) settings = saved;
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && !ARDUINO_USB_MODE
  USB.onEvent(ARDUINO_USB_STARTED_EVENT, [](void *, esp_event_base_t, int32_t, void *) {
    usbMountGeneration.fetch_add(1, std::memory_order_relaxed);
  });
  usbMountedAtSetup = static_cast<bool>(USB);
#endif
  Serial.begin(settings.hostSerialBaud);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  logSetOutput(firmwareDiagnostics);
  logSetLevel(settings.links.logLevel);
  serialTrigger(kSerialTriggerSeconds);
  constexpr char banner[] = "# MediBrick Spirometer firmware. Send ? for help.\n";
  usbOutput.push(banner, sizeof(banner) - 1);

  // Keep the shared 5 V branch powered whenever the Spirometer is awake.
  flowPowerEnabled = true;
  restorePeripheralPins();
  panel.setContrast(settings.oledContrast);
  applyProfileClock(settings);
  sampleBatteryBeforeAcquisition();
  measurementRequested = settings.autostart && settings.mode != MeasurementMode::Off;

  if (bootReport.settingsSource == SettingsRead::Invalid) LOGW("Invalid saved settings. Using defaults.");
  if (!busReady) LOGE("I2C setup failed. USB and BLE remain available.");
  else {
    if (!panel.hasGauge()) LOGW("MAX17048 battery gauge unavailable.");
    if (!panel.hasDisplay()) LOGW("SSD1306 display unavailable.");
  }

  if (busReady && measurementRequested) {
    applyProfilePressure(settings, true);
    if (hasFlow(settings.mode)) {
      startFlowAcquisition();
      if (!flowSensor.running() && flowPowerEnabled) {
        flowStartupRetries = kFlowStartupRetries;
        lastFlowStartupAttemptMs = millis();
      }
    }
  }
  lastStatusMs = millis();
  if (settings.links.bleEnabled) startConfiguredBle();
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
  commandReply.enqueue(usbOutput, usbReplyLosses);
  servicePanel(millis());
}

// ===== Main loop and service order =====
// Check D9, then sample and integrate flow before panel, command, and link work.

void loop() {
  ++foregroundPasses;
  serviceSleepButton();
  if (!rebootPending && !sleepPending) {
    serviceFlowStartupRetry();
    startPendingVolume();
    if (const auto *sample = flowSensor.service()) volumeCapture.update(sample->timeUs, sample->slm);
    volumeCapture.checkGap(micros());
    pressureSensor.service();
  }
  refreshBleSession();
  refreshUsbSession();
  const uint32_t panelServiceMs = millis();
  serviceSensorReadNotices(panelServiceMs);
  servicePanel(panelServiceMs);

  if (!rebootPending && !sleepPending) {
    if (usbSessionSeen) serviceCommands(Serial, usbReader, usbOutput, CommandSource::Usb);
    if (!rebootPending && !bleChangePending && bleSessionReady()) {
      serviceCommands(ble, bleReader, bleOutput, CommandSource::Ble);
    }
  }

  serviceStatusOutput();
  if (usbSessionSeen) {
    firmwareDiagnostics.drain();
    bleDiagnostics.drain();
  }
  drainUsbOutput();
  drainBleOutput();
  checkBleProgress();
  serviceBleChange();
  serviceSleepShutdown();
  if (rebootPending && !bleOn && !bleChangePending &&
      millis() - rebootRequestedMs >= 250 && (!Serial || usbOutput.available() == 0 ||
                                             millis() - rebootRequestedMs >= 1000)) {
    quiesceAcquisitionForShutdown();
    ESP.restart();
  }
  if (flowSensor.running() && !rebootPending && !sleepPending) yield();
  else delay(1);
}
