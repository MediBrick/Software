/*
 * MediBrick Activity v2 firmware for the Adafruit Feather ESP32-S3.
 * Open USB Serial and send ? for help, i for status, or z to toggle CSV telemetry.
 * D5 (BMI323), D6 (BMM350), and D9 (BMP581) timestamp data-ready edges.
 * The foreground loop reads the shared I2C bus, updates Fusion, and handles USB and BLE.
 * An independent UART1 task handles the MAX-M10S, which starts powered off.
 * Tap D12 to switch screens. Hold for two seconds and release to sleep.
 */

#include <Arduino.h>
#include <BLESerial.h>
#include <Linereader.h>
#include <atomic>
#include <Preferences.h>
#include <cstdlib>
#include <RingBuffer.h>
#include <logger.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_heap_caps.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <freertos/idf_additions.h>
#include <algorithm>
#include <cerrno>
#include <cfloat>
#include <cstdarg>
#include <cmath>
#include <cstring>
#include <optional>

#include "../ActivityBrickV2Board.h"
#include "ActivityPanel.h"
#include "../../../Common/PanelPages.h"
#include "CalibrationCapture.h"
#include "CalibrationSite.h"
#include "GnssReceiver.h"
#include "SensorAcquisition.h"

namespace Board = ActivityBrickV2;
namespace GnssBoard = Board::Gnss;

struct BarometerReadout {
  double absoluteMbar;
  double pressureMbar;
  double altitudeM;
};

struct GnssVelocity {
  double north;
  double east;
  double down;

  double magnitude() const { return std::sqrt(north * north + east * east + down * down); }
};

// User settings
constexpr uint32_t kDefaultSerialBaud = 500000; // Native USB CDC ignores this rate.
constexpr uint32_t kMinSerialBaud = 9600;
constexpr uint32_t kMaxSerialBaud = 2000000;
constexpr uint32_t kFastI2cHz = 400000;
constexpr uint32_t kSerialTriggerSeconds = 0; // Set a wait in seconds for bench use.
constexpr uint8_t kDefaultSampleDecimation = 4; // About 25 rows/s at the default 100 Hz IMU rate.
constexpr uint32_t kDefaultUsbPayloadBps = 200000;
constexpr uint32_t kDefaultBlePayloadBps = 30000;
constexpr uint32_t kMinLinkPayloadBps = 500;
constexpr uint32_t kMaxLinkPayloadBps = 4000000;
// Keep the NVS field size for older settings. BLESerial uses 10 of the
// 31 scan-response bytes for the name header, appearance, and manufacturer data.
constexpr size_t kStoredBleNameMax = 24;
constexpr size_t kBleNameMax = 21;
constexpr int8_t kBlePowerAuto = 127;
constexpr int8_t kBlePowerMin = -24;
constexpr int8_t kBlePowerMax = 9;
constexpr uint32_t kBleStallMs = 5000;
constexpr uint32_t kBleReplyDrainMs = 1000;
constexpr uint32_t kBlePeerCloseMs = 1500;
constexpr uint32_t kBlePeerRetryMs = 250;
constexpr uint8_t kDataUsb = 1;
constexpr uint8_t kDataBle = 2;
constexpr uint8_t kDataAll = kDataUsb | kDataBle;
constexpr uint32_t kButtonDebounceMs = 50;
constexpr uint32_t kSleepHoldMs = 2000;
constexpr uint32_t kMotionSetupRetryMs = 50;
constexpr uint16_t kI2cDiagnosticTimeoutMs = 10;
constexpr TickType_t kAcquisitionWaitTicks = 2;
constexpr double kStandardSeaLevelMbar = 1013.25;

constexpr uint32_t kMaxMagAgePeriods = 2; // Accept magnetic readings up to two BMM350 periods old.
constexpr uint32_t kMaxStillQuietMs = (UINT32_MAX / 2) / 1000; // Within half the microsecond counter range.

struct LinkSettings {
  uint8_t bleEnabled = 0;
  uint8_t bleMode = 3;
  int8_t blePower = kBlePowerAuto;
  uint8_t dataLinks = kDataUsb;
  uint8_t usbDecimation = kDefaultSampleDecimation; // Shared decimation in profiles through v14.
  uint8_t logLevel = LOG_LEVEL_INFO;
  char bleName[kStoredBleNameMax + 1] = "MediBrickActivity";
};

enum class CommandSource { Usb, Ble };
enum class MeasurementMode : uint8_t { Off, BodySensors, BodyBarometer, Gnss, BodyAll, Fusion, FusionBarometer, FusionAll };

struct FusionSettings {
  uint8_t useMagnetometer = 1;
  uint8_t useCalibration = 1;
  uint8_t motionOutput = 0;
  uint8_t reserved = 0;
  SensorCalibration calibration{};
};

struct StillnessSettings {
  float accelG = 0.06f;
  float gyroDps = 3.0f;
  uint32_t quietMs = 250;
};

enum class BarometerPreset : uint8_t { Balanced, Quiet, Fast };

struct BarometerProfile {
  const char *name;
  BarometerSampling sampling;
};

constexpr BarometerProfile kBarometerProfiles[] = {
    {"Balanced", {Board::Bmp581::kSampleRateHz, Board::Bmp581::kOdrSetting, Board::Bmp581::kPressureOsrSetting,
                  Board::Bmp581::kTemperatureOsrSetting, BMP5_IIR_FILTER_BYPASS}},
    {"Quiet", {10, BMP5_ODR_10_HZ, BMP5_OVERSAMPLING_64X, BMP5_OVERSAMPLING_4X, BMP5_IIR_FILTER_COEFF_3}},
    {"Fast", {50, BMP5_ODR_50_HZ, BMP5_OVERSAMPLING_4X, BMP5_OVERSAMPLING_1X, BMP5_IIR_FILTER_BYPASS}},
};

// Persist one versioned record for sensor, link, and measurement settings.
struct Settings {
  uint8_t version = 15;
  uint8_t imuOdr = Board::Bmi323::kOdrSetting;
  uint8_t accelRange = Board::Bmi323::kAccelRangeSetting;
  uint8_t gyroRange = Board::Bmi323::kGyroRangeSetting;
  uint8_t accelAverage = Board::Bmi323::kAveragingSetting;
  uint8_t gyroAverage = Board::Bmi323::kAveragingSetting;
  uint8_t accelMode = Board::Bmi323::kModeSetting;
  uint8_t gyroMode = Board::Bmi323::kModeSetting;
  uint8_t accelBandwidth = BMI3_ACC_BW_ODR_QUARTER;
  uint8_t gyroBandwidth = BMI3_GYR_BW_ODR_QUARTER;
  uint8_t magOdr = Board::Bmm350::kOdrSetting;
  uint8_t magAverage = Board::Bmm350::kAveragingSetting;
  LinkSettings links{};
  MeasurementMode mode = MeasurementMode::BodyBarometer;
  uint8_t autostart = 1;
  uint8_t fastI2c = 0;
  uint8_t gnssRateHz = GnssBoard::MaxM10s::kNavigationHz;
  uint8_t oledContrast = ActivityPanel::kDefaultContrast; // Reuses the reserved byte in v11.
  uint32_t hostSerialBaud = kDefaultSerialBaud;
  FusionSettings fusion{};
  StillnessSettings stillness{};
  float gravityMps2 = UUtzinger_Motion::kStandardGravity;
  CalibrationSite calibrationSite{};
  BarometerPreset barometerPreset = BarometerPreset::Balanced;
  uint8_t gnssEnabled = 0;
  uint32_t usbPayloadBps = kDefaultUsbPayloadBps;
  uint32_t blePayloadBps = kDefaultBlePayloadBps;
  uint8_t bleDecimation = kDefaultSampleDecimation;
};

constexpr Settings kDefaultSettings{};
constexpr char kSettingsNamespace[] = "ActivityV2";
constexpr char kSettingsKey[] = "sensors";
constexpr uint16_t kGyroRanges[] = {125, 250, 500, 1000, 2000};
constexpr size_t kV1SettingsBytes = 12;
constexpr size_t kV2SettingsBytes = 43;
constexpr size_t kV3SettingsBytes = 45;
constexpr size_t kV4SettingsBytes = 52;
constexpr size_t kV5SettingsBytes = 236;
constexpr size_t kV6ToV8SettingsBytes = 200;
constexpr size_t kV9SettingsBytes = 212;
constexpr size_t kV10SettingsBytes = 216;
constexpr size_t kV11ToV12SettingsBytes = 232;
constexpr size_t kV13ToV14SettingsBytes = 236;
struct LegacyV5Calibration {
  FusionVector offset;
  FusionVector sensitivity;
  FusionMatrix matrix;
};
struct LegacyV5Fusion {
  uint8_t useMagnetometer;
  uint8_t useCalibration;
  uint8_t reserved[2];
  LegacyV5Calibration accel;
  LegacyV5Calibration gyro;
  LegacyV5Calibration mag;
};
static_assert(offsetof(Settings, links) == kV1SettingsBytes &&
              offsetof(Settings, mode) == kV2SettingsBytes &&
              offsetof(Settings, fastI2c) == kV3SettingsBytes &&
              offsetof(Settings, oledContrast) == 47 &&
              offsetof(Settings, hostSerialBaud) == 48 &&
              offsetof(Settings, fusion) == kV4SettingsBytes &&
              offsetof(FusionSettings, calibration) == 4 &&
              offsetof(Settings, stillness) == kV6ToV8SettingsBytes &&
              offsetof(Settings, gravityMps2) == kV9SettingsBytes &&
              offsetof(Settings, calibrationSite) == kV10SettingsBytes &&
              offsetof(Settings, barometerPreset) == kV11ToV12SettingsBytes &&
              offsetof(Settings, gnssEnabled) == 233 &&
              offsetof(Settings, usbPayloadBps) == kV13ToV14SettingsBytes &&
              offsetof(Settings, blePayloadBps) == 240 && offsetof(Settings, bleDecimation) == 244 &&
              sizeof(Settings) == 248 &&
              offsetof(LegacyV5Fusion, accel) == 4 && sizeof(LegacyV5Fusion) == kV5SettingsBytes - kV4SettingsBytes,
              "Update the NVS schema when the settings layout changes.");

enum class SettingsRead { Loaded, Missing, Invalid };

const BarometerProfile &barometerProfile(BarometerPreset preset) {
  return kBarometerProfiles[static_cast<uint8_t>(preset)];
}

const char *measurementModeName(MeasurementMode mode);
const char *measurementModeName(MeasurementMode mode) {
  static constexpr const char *names[] = {"Off", "Body Sensors", "Body Sensors + Barometer", "GNSS", "Body Sensors + Barometer + GNSS",
                                         "Fusion", "Fusion + Barometer", "Fusion + Barometer + GNSS"};
  return names[static_cast<uint8_t>(mode)];
}

bool modeRunsFusion(MeasurementMode mode);
bool modeRunsFusion(MeasurementMode mode) {
  return mode >= MeasurementMode::Fusion;
}

bool modeHasMotionSensors(MeasurementMode mode);
bool modeHasMotionSensors(MeasurementMode mode) {
  return mode == MeasurementMode::BodySensors || mode == MeasurementMode::BodyBarometer ||
         mode == MeasurementMode::BodyAll || modeRunsFusion(mode);
}

bool modeHasBarometer(MeasurementMode mode);
bool modeHasBarometer(MeasurementMode mode) {
  return mode == MeasurementMode::BodyBarometer || mode == MeasurementMode::BodyAll ||
         mode == MeasurementMode::FusionBarometer || mode == MeasurementMode::FusionAll;
}

bool modeHasGnss(MeasurementMode mode);
bool modeHasGnss(MeasurementMode mode) {
  return mode == MeasurementMode::Gnss || mode == MeasurementMode::BodyAll || mode == MeasurementMode::FusionAll;
}

uint32_t imuRateHz(const Settings &s) {
  return 25U << (s.imuOdr - BMI3_ACC_ODR_25HZ);
}

uint32_t magPeriodUs(const Settings &s) {
  return 2500UL << (s.magOdr - BMM350_DATA_RATE_400HZ);
}

uint32_t i2cClockHz(const Settings &s) {
  return s.fastI2c ? kFastI2cHz : Board::I2c::kClockHz;
}

bool validBleName(const char *name, size_t maxLength = kBleNameMax) {
  const size_t length = strnlen(name, maxLength + 1);
  if (length == 0 || length > maxLength) return false;
  for (size_t i = 0; i < length; ++i) {
    if (name[i] < ' ' || name[i] > '~') return false;
  }
  return true;
}

bool validOffsetAndSensitivity(FusionVector offsets, FusionVector sensitivities) {
  for (float offset : offsets.array) {
    if (!std::isfinite(offset)) return false;
  }
  for (float sensitivity : sensitivities.array) {
    if (!std::isfinite(sensitivity) || sensitivity <= 0) return false;
  }
  return true;
}

double matrixDeterminant(const FusionMatrix &matrix) {
  const auto &m = matrix.array;
  const double a = m[0], b = m[1], c = m[2];
  const double d = m[3], e = m[4], f = m[5];
  const double g = m[6], h = m[7], i = m[8];
  return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
}

bool validMagAlignment(const FusionMatrix &rotation) {
  // Allow for roundoff in printed rotation coefficients.
  constexpr double tolerance = 0.001;
  for (size_t row = 0; row < 3; ++row) {
    for (size_t other = row; other < 3; ++other) {
      double dot = 0;
      for (size_t axis = 0; axis < 3; ++axis) {
        dot += static_cast<double>(rotation.array[3 * row + axis]) * rotation.array[3 * other + axis];
      }
      if (!(std::fabs(dot - (row == other ? 1.0 : 0.0)) <= tolerance)) return false;
    }
  }
  return matrixDeterminant(rotation) > 0;
}

bool validFusionSettings(const FusionSettings &config) {
  const auto &accel = config.calibration.accelCalibration;
  const auto &gyro = config.calibration.gyroCalibration;
  const auto &mag = config.calibration.magCalibration;
  if (config.useMagnetometer > 1 || config.useCalibration > 1 || config.motionOutput > 1 ||
      !validOffsetAndSensitivity(accel.offset, accel.sensitivity) ||
      !validOffsetAndSensitivity(gyro.offset, gyro.sensitivity) ||
      !validOffsetAndSensitivity(mag.hardIron, mag.sensitivity)) return false;
  for (float value : mag.softIron.array) {
    if (!std::isfinite(value)) return false;
  }
  return matrixDeterminant(mag.softIron) != 0 && validMagAlignment(mag.misalignment);
}

bool validStillness(const StillnessSettings &s) {
  const float accelSquared = s.accelG * s.accelG;
  const float gyroSquared = s.gyroDps * s.gyroDps;
  return s.accelG > 0 && accelSquared > 0 && std::isfinite(accelSquared) &&
         s.gyroDps > 0 && gyroSquared > 0 && std::isfinite(gyroSquared) &&
         s.quietMs <= kMaxStillQuietMs;
}

bool validLinkPayloadEstimate(double bytesPerSecond) {
  return bytesPerSecond >= kMinLinkPayloadBps && bytesPerSecond <= kMaxLinkPayloadBps &&
         std::floor(bytesPerSecond) == bytesPerSecond;
}

// Keep both IMU channels active for paired Fusion input. Check the low-power
// averaging limit and reject BMM350 combinations Bosch would silently reduce.
bool validSettings(const Settings &s) {
  if (s.version != kDefaultSettings.version ||
      s.mode > MeasurementMode::FusionAll || s.autostart > 1 || s.barometerPreset > BarometerPreset::Fast ||
      s.gnssEnabled > 1 || s.gnssRateHz < 1 || s.gnssRateHz > GnssReceiver::kMaxRateHz ||
      s.fastI2c > 1 || s.hostSerialBaud < kMinSerialBaud || s.hostSerialBaud > kMaxSerialBaud ||
      s.imuOdr < BMI3_ACC_ODR_25HZ || s.imuOdr > BMI3_ACC_ODR_400HZ ||
      s.accelRange > BMI3_ACC_RANGE_16G || s.gyroRange > BMI3_GYR_RANGE_2000DPS ||
      s.accelAverage > BMI3_ACC_AVG64 || s.gyroAverage > BMI3_GYR_AVG64 ||
      s.accelBandwidth > BMI3_ACC_BW_ODR_QUARTER || s.gyroBandwidth > BMI3_GYR_BW_ODR_QUARTER ||
      s.magOdr < BMM350_DATA_RATE_400HZ || s.magOdr > BMM350_DATA_RATE_1_5625HZ ||
      s.magAverage > BMM350_AVERAGING_8 ||
      s.links.bleEnabled > 1 || s.links.bleMode > 3 ||
      (s.links.blePower != kBlePowerAuto && (s.links.blePower < kBlePowerMin || s.links.blePower > kBlePowerMax)) ||
      (s.links.dataLinks & ~kDataAll) != 0 || s.links.usbDecimation == 0 || s.bleDecimation == 0 ||
      !validLinkPayloadEstimate(s.usbPayloadBps) || !validLinkPayloadEstimate(s.blePayloadBps) ||
      s.links.logLevel > LOG_LEVEL_NONE ||
      !validBleName(s.links.bleName) || !validFusionSettings(s.fusion) || !validStillness(s.stillness) ||
      !validLocalGravity(s.gravityMps2) ||
      (s.calibrationSite.configured() && !s.calibrationSite.valid())) return false;

  const auto validMode = [odr = s.imuOdr](uint8_t mode, uint8_t avg) {
    return mode == BMI3_ACC_MODE_NORMAL || mode == BMI3_ACC_MODE_HIGH_PERF ||
           (mode == BMI3_ACC_MODE_LOW_PWR && avg < BMI3_ACC_ODR_6400HZ - odr);
  };
  const uint8_t maxMagAverage = s.magOdr <= BMM350_DATA_RATE_100HZ
                                  ? s.magOdr - BMM350_DATA_RATE_400HZ
                                  : BMM350_AVERAGING_8;
  return validMode(s.accelMode, s.accelAverage) && validMode(s.gyroMode, s.gyroAverage) &&
         s.magAverage <= maxMagAverage;
}

SettingsRead readSettings(Settings &result) {
  Preferences prefs;
  if (!prefs.begin(kSettingsNamespace, true) || !prefs.isKey(kSettingsKey)) return SettingsRead::Missing;
  Settings stored = kDefaultSettings;
  const size_t length = prefs.getBytesLength(kSettingsKey);
  if (length != sizeof(stored) && length != kV1SettingsBytes && length != kV2SettingsBytes &&
      length != kV3SettingsBytes && length != kV4SettingsBytes && length != kV5SettingsBytes &&
      length != kV6ToV8SettingsBytes && length != kV9SettingsBytes && length != kV10SettingsBytes &&
      length != kV11ToV12SettingsBytes && length != kV13ToV14SettingsBytes) {
    return SettingsRead::Invalid;
  }
  if (prefs.getBytes(kSettingsKey, &stored, length) != length) return SettingsRead::Invalid;
  // V5, v13, and v14 occupy 236 bytes, so their version byte selects the layout.
  const uint8_t recordVersion = length == kV1SettingsBytes ? 1 : length == kV2SettingsBytes ? 2 :
                                length == kV3SettingsBytes ? 3 : length == kV4SettingsBytes ? 4 :
                                length == kV5SettingsBytes && stored.version == 5 ? 5 : length == kV9SettingsBytes ? 9 :
                                length == kV10SettingsBytes ? 10 : length == kV11ToV12SettingsBytes ? 12 :
                                length == kV13ToV14SettingsBytes ? (stored.version == 13 ? 13 : 14) :
                                kDefaultSettings.version;
  if (recordVersion == 5) {
    // The v5 suffix uses a different layout for calibration and all later fields.
    LegacyV5Fusion legacy;
    const auto *bytes = reinterpret_cast<const uint8_t *>(&stored);
    std::memcpy(&legacy, bytes + kV4SettingsBytes, sizeof(legacy));
    Settings migrated = kDefaultSettings;
    std::memcpy(reinterpret_cast<uint8_t *>(&migrated), bytes, kV4SettingsBytes);
    stored = migrated;
    stored.fusion.useMagnetometer = legacy.useMagnetometer;
    stored.fusion.useCalibration = legacy.useCalibration;
    auto &calibration = stored.fusion.calibration;
    calibration.accelCalibration = {legacy.accel.offset, legacy.accel.sensitivity};
    calibration.gyroCalibration = {legacy.gyro.offset, legacy.gyro.sensitivity};
    calibration.magCalibration.hardIron = legacy.mag.offset;
    calibration.magCalibration.sensitivity = legacy.mag.sensitivity;
    // V5 Fmm was the native magnetic correction. Keep it as soft iron.
    calibration.magCalibration.softIron = legacy.mag.matrix;
  }
  if (length == kV6ToV8SettingsBytes) {
    if (stored.version < 6 || stored.version > 8) return SettingsRead::Invalid;
    if (stored.version == 6) {
      if (stored.mode > MeasurementMode::BodyAll) return SettingsRead::Invalid;
      stored.fusion.motionOutput = kDefaultSettings.fusion.motionOutput;
    }
  } else if (stored.version != recordVersion && !(length == kV11ToV12SettingsBytes && stored.version == 11)) {
    return SettingsRead::Invalid;
  }
  if (stored.version < 8) stored.gnssRateHz = kDefaultSettings.gnssRateHz;
  if (stored.version < 12) stored.oledContrast = kDefaultSettings.oledContrast;
  if (stored.version < 14) stored.gnssEnabled = modeHasGnss(stored.mode);
  if (stored.version < 15) stored.bleDecimation = stored.links.usbDecimation;
  stored.version = kDefaultSettings.version;
  // Shorten valid legacy names without discarding the rest of the saved settings.
  if (validBleName(stored.links.bleName, kStoredBleNameMax)) {
    stored.links.bleName[kBleNameMax] = '\0';
  }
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

// Owns I2C initialization and sensor reads in the foreground loop.
SensorAcquisition acquisition;
ActivityPanel panel(Wire);
CalibrationCapture calibrationCapture;
bool panelTextDirty = true;
Settings settings = kDefaultSettings;
uint8_t panelTimeoutOverrideMs = 0; // Default until explicitly overridden for a bench comparison.
bool panelServiceEnabled = true;
bool oledEnabled = true;
enum class AcquisitionWait { ModeDefault, Off, On };
AcquisitionWait acquisitionWait = AcquisitionWait::ModeDefault;
uint32_t acquisitionSensorWakes = 0;
uint32_t acquisitionTimeoutWakes = 0;
UUtzinger_Fusion fusion;
bool measurementRunning = false;
bool fusionReady = false;
bool fusionMoving = false;
uint32_t fusionSkipped = 0;
uint32_t fusionGaps = 0;
uint32_t fusionDuplicateTimestamps = 0;
uint32_t fusionInvalidSamples = 0;
uint32_t fusionMagMissing = 0;
uint32_t maxAcquisitionUs = 0;

struct SetupFailure {
  const char *operation = nullptr;
  int8_t status = 0;
};

constexpr uint8_t kI2cProbeAddresses[] = {Board::Bmi323::kAddress, Board::Bmm350::kAddress, Board::Bmp581::kAddress,
                                          Board::Panel::kBatteryGaugeAddress, Board::Panel::kOledAddress};
struct I2cProbe {
  const char *operation = nullptr;
  uint32_t clockHz = 0;
  uint8_t sda = 0;
  uint8_t scl = 0;
  uint8_t status[sizeof(kI2cProbeAddresses)]{};
};
I2cProbe lastI2cFailureProbe;
struct I2cRecovery {
  uint32_t attempts = 0;
  uint32_t clockHz = 0;
  bool reopened = false;
  bool motionRequested = false;
  bool motionReady = false;
  bool barometerRequested = false;
  bool barometerReady = false;
  SetupFailure motionFailure{};
  SetupFailure barometerFailure{};
};
I2cRecovery lastI2cRecovery;
SetupFailure lastRejectedChange;
SetupFailure lastRollbackFailure;
unsigned probeI2c(I2cProbe &probe, const char *operation);
void printI2cProbe(Print &output, const I2cProbe &probe);

struct BootReport {
  Settings profile{};
  const char *profileSource = "defaults";
  SetupFailure rejectedProfile{};
  SetupFailure motionSetup{};
  SetupFailure barometerSetup{};
  SetupFailure savedBarometerFailure{};
  bool motionDefaultsApplied = false;
  bool barometerDefaultsApplied = false;
  bool wokeFromButton = false;
  bool gnssRequested = false;
  bool measurementRunning = false;
  bool fusionReady = false;
  bool bleReady = false;
};
BootReport bootReport;

struct SensorCounts {
  uint32_t edges;
  uint32_t samples;
  uint32_t missed;
  uint32_t errors;
};

// Track foreground observations independently of the drivers' lifetime counters.
struct SensorHealth {
  SensorCounts previous{};
  uint32_t lastEdgeMs = 0;
  uint32_t lastSampleMs = 0;
  uint32_t rateStartedMs = 0;
  uint32_t rateStartSamples = 0;
  uint32_t rateWindowMs = 0;
  uint32_t lastIssueMs = 0;
  uint32_t lastWarningMs = 0;
  float observedHz = 0;
  const char *fault = nullptr;
  bool active = false;
  bool haveSample = false;
  bool rateMeasured = false;
  bool warningSent = false;
  bool sampleAfterIssue = false;
};
SensorHealth imuHealth, magHealth, baroHealth;
constexpr uint32_t kDiagnosticWarningIntervalMs = 5000;
constexpr uint32_t kDiagnosticRecoveryMs = 1000;
constexpr uint32_t kOledRecoveryLogIntervalMs = 30000;
constexpr uint32_t kMinimumSampleTimeoutMs = 250;

SensorCounts imuCounts(const SensorAcquisition::Stats &stats);
SensorCounts imuCounts(const SensorAcquisition::Stats &stats) {
  return {stats.imuEdges, stats.imuSamples, stats.imuMissed, stats.imuErrors};
}

SensorCounts magCounts(const SensorAcquisition::Stats &stats);
SensorCounts magCounts(const SensorAcquisition::Stats &stats) {
  return {stats.magEdges, stats.magSamples, stats.magMissed, stats.magErrors};
}

SensorCounts baroCounts(const SensorAcquisition::Stats &stats);
SensorCounts baroCounts(const SensorAcquisition::Stats &stats) {
  return {stats.baroEdges, stats.baroSamples, stats.baroMissed, stats.baroErrors};
}

double seaLevelPressureMbar = kStandardSeaLevelMbar;
double zeroPressureMbar = 0; // Zero means absolute readout mode.

// Standard-atmosphere pressure altitude. A zeroed altitude is the difference
// between the current and zero-point altitudes evaluated with the same datum.
double pressureAltitudeM(double pressureMbar) {
  return 44330.77 * (1.0 - std::pow(pressureMbar / seaLevelPressureMbar, 0.190263));
}

BarometerReadout barometerReadout(float pressurePa) {
  const double absoluteMbar = pressurePa / 100.0;
  const double zeroAltitudeM = zeroPressureMbar > 0 ? pressureAltitudeM(zeroPressureMbar) : 0;
  return {absoluteMbar, absoluteMbar - zeroPressureMbar, pressureAltitudeM(absoluteMbar) - zeroAltitudeM};
}

GnssReceiver gnss;

// Queue the bordered menu on the issuing link, even when CSV is enabled.
constexpr char kFirmwareVersion[] = "v0.1.1";
constexpr char kHelpBorder[] = "===================================================================================";
constexpr char kHelpRows[][sizeof(kHelpBorder)] = {
    "| GENERAL COMMANDS                       | DATA AND START/STOP                    |",
    "|----------------------------------------|----------------------------------------|",
    "| ?: show this help                      | z: toggle reporting on selected links  |",
    "| s: show current settings               | zS / zs: USB telemetry on / off        |",
    "| i: show boot report, status, limits    | zB / zb: BLE telemetry on / off        |",
    "| x: reboot                              | zA / za: both links on / off           |",
    "| D12: tap to change display page        | .: toggle measurement                  |",
    "|  hold 2 s and release to sleep         | >: start measurement                   |",
    "|  press D12 again to wake               | <: stop measurement                    |",
    "| l / l<0-5>: show / set logger level    | H: show data field headers             |",
    "|  0 debug, 1 info, 2 warning, 3 error   | A / A0 / A1: show / disable / enable   |",
    "|  4 critical, 5 none                    |  acquisition autostart at boot         |",
    "|========================================|========================================|",
    "| PERSISTENCE                            | MEASUREMENT MODES                      |",
    "|----------------------------------------|----------------------------------------|",
    "| Ps: save NVS settings                  | m: show mode and run state             |",
    "|                                        | m0: acquisition off, m1: Body Sensors  |",
    "| Pl: load NVS settings                  | m2: Body + Barometer, m3: GNSS only    |",
    "| Pd: print NVS settings                 | m4: Body Sensors + Barometer + GNSS    |",
    "| Pc: clear NVS settings                 | m5: Fusion, m6: Fusion + Barometer     |",
    "| Pr: apply board defaults               | m7: Fusion + Barometer + GNSS          |",
    "|========================================|========================================|",
    "| ENGINEERING: BMI323 IMU                | ENGINEERING: BMM350 MAGNETOMETER       |",
    "|----------------------------------------|----------------------------------------|",
    "| I: show accel and gyro XYZ + norm      | M: show magnetic XYZ + norm in uT      |",
    "| R<Hz>: 25/50/100/200/400 Hz            | Mr<Hz>,<avg>: rate and averaging       |",
    "| Ia<g>,<avg>,<mode>,<bw>: accel         |  1.5625 to 400 Hz in powers of two     |",
    "| Ig<dps>,<avg>,<mode>,<bw>: gyro        |  avg: 1, 2, 4, 8                       |",
    "|  g: 2/4/8/16 dps:125/250/500/1000/2000 |  400/200/100/<=50 Hz: max avg 1/2/4/8  |",
    "|  avg: 1/2/4/8/16/32/64  bw: ODR/(2|4)  |                                        |",
    "|  mode: 3 low, 4 normal, 7 high         |                                        |",
    "|  low mode: rate x avg < 6400           |                                        |",
    "|========================================|========================================|",
    "| ENGINEERING: BMP581 BAROMETER          | ENGINEERING: MAX-M10S GNSS             |",
    "|----------------------------------------|----------------------------------------|",
    "| Q: show pressure, altitude, temp       | G: show latest GNSS CSV record         |",
    "| Qz: show absolute pressure/altitude    | Gs: power, fix, data age, sample rate  |",
    "| QZ: zero pressure and altitude         | G1 / G0: power on / off (save with Ps) |",
    "| Qp<mbar>: set sea-level reference      | Gr<1-3>: NAV-PVT Hz (default 1)        |",
    "| Qm: show BMP581 profile                |                                        |",
    "| Qm0/Qm1/Qm2: Balanced/Quiet/Fast       |                                        |",
    "|========================================|========================================|",
    "| ENGINEERING: FUSION (acc,gyr,[mag])    | Fgr<m/s^2>: local gravity reference    |",
    "|----------------------------------------| Fs: show Fusion settings               |",
    "| F: Euler + residual NED acceleration   . Fao/Fas<x,y,z>: accel offset, scale    |",
    "| Fm / FM: magnetic feedback off / on    . Fgo/Fgs<x,y,z>: gyro offset, scale     |",
    "| Fc / FC: calibration off / on          . Fmo/Fms<x,y,z>: mag offset, scale      |",
    "| Fmr<3x3>: mag alignment rotation       . Fmm<3x3>: soft iron                    |",
    "|========================================|========================================|",
    "| ENGINEERING: MOTION (detects stillness, attempts velocity and postion)          |",
    "|----------------------------------------|----------------------------------------|",
    "| T: show pose and motion state          . Tz: zero velocity and position         |",
    "|  shows NED accel, gyro, vel., position .  uses the current orientation          |",
    "| T0 / T1: motion output off / on        . Ts<g>,<deg/s>,<ms>: stillness          |",
    "|  adds NED velocity/position to Fusion  . Ts: show thresholds                    |",
    "|========================================|========================================|",
    "| ENGINEERING: CALIBRATION  (uses WMM2025 for mag and WGS-84 for gravity)         |",
    "|----------------------------------------|----------------------------------------|",
    "| C1: capture accel/mag for 2 minutes    . C: capture status, C0: discard RAM     |",
    "| Cl[<lat>,<lon>[,<h>[,<year>]]]         . Cl: show site, Cl0 clears it           |",
    "| Ce: export calibration CSV over USB    . Cw: retry saving RAM capture           |",
    "|========================================|========================================|",
    "| ENGINEERING: OLED                      | LINK: I2C                              |",
    "|----------------------------------------|----------------------------------------|",
    "| O / o: OLED on / off (this session)    | Lir: restart I2C controller            |",
    "| Oc / Oc<0-255>: OLED contrast          | Li / LI: I2C 100 / 400 kHz             |",
    "|========================================|========================================|",
    "| LINK: USB                              |                                        |",
    "|----------------------------------------| Lsa / Lsa<n>: decimation 1..255        |",
    "| Ls<baud>: 9600..2000000, at boot       . Lsu / Lsu<bytes/s>: throughput est.    |",
    "|  ignored by native USB CDC             . Lss: transport status                  |",
    "| Lsu / Lbu: 500..4000000 bytes/s        . Lsr: show nominal row rates            |",
    "|========================================|========================================|",
    "| LINK: BLUETOOTH                        | Lbm<0-3>: BLE link mode, restarts rad  |",
    "|----------------------------------------|  0 Fast, 1 LowPower,                   |",
    "| Lb / LB: BLE stop / start (default off).  2 LongRange, 3 Balanced (default)     |",
    "| Lbn<name>: 1-21 ASCII, next radio start. Lba / Lba<n>: decimation 1..255        |",
    "| Lbp<dBm>: TX power, -24..+9 dBm        . Lbu / Lbu<bytes/s>: throughput est.    |",
    "| Lbpd: restore mode power, restarts rad .  500..4000000 bytes/s                  |",
    "| Lbs: transport status                  . Lbr: show nominal row rates            |",
    "|========================================|========================================|",
    "| DEBUGGING                              | Lq / Lq0 / Lq1: sensor wait policy     |",
    "|----------------------------------------| Lw<0-2>: panel timeout default/1/2 ms  |",
    "| Lp / Lp0 / Lp1: OLED I2C service       . Lqd: restore mode default sensor wait  |",
    "===================================================================================",
    "| Save settings with Ps to restore them at boot.                                  |",
};

// Include the title, its two borders, and CRLF on each line.
constexpr char kReplyPrefix[] = "[#] ";
constexpr size_t kUsbReplyBytes =
    (sizeof(kHelpRows) / sizeof(kHelpRows[0]) + 3) * (sizeof(kHelpBorder) + sizeof(kReplyPrefix));
// The ring buffer requires a power-of-two capacity. Reserve enough for
// the complete expanded help menu and telemetry on each link.
constexpr size_t kUsbQueueBytes = 16384;
constexpr size_t kUsbRowBytes = 512;
constexpr size_t kGnssRowBytes = 256;
static_assert(kUsbReplyBytes + kUsbRowBytes <= kUsbQueueBytes, "USB queue must fit help and a telemetry row.");
constexpr size_t kUsbWriteBytesPerPass = 256;
using OutputQueue = RingBuffer<char, kUsbQueueBytes>;
OutputQueue usbOutput;
OutputQueue bleOutput;
constexpr uint32_t kUsbDetachMs = 100;
bool usbBusPresent = false;
bool usbHostReady = false;
bool usbSessionActive = false;
bool usbDetachPending = false;
uint32_t usbDetachStartedMs = 0;
uint32_t usbQueueResets = 0;
uint32_t usbReplyDrops = 0;
uint32_t bleReplyDrops = 0;
uint32_t telemetryFormatErrors = 0;
BLESerial ble;
bool bleOn = false;
bool bleSubscribed = false;
bool dataReporting = false;
enum class BleChange { Idle, DrainReply, ClosePeer };
BleChange bleChange = BleChange::Idle;
CommandSource bleReplySource = CommandSource::Usb;
uint32_t bleChangeAtMs = 0;
uint32_t bleReplyBusyMs = 0;
std::atomic<uint32_t> bleSessionChanges{0};
std::atomic<uint32_t> blePeerDisconnects{0};
uint32_t handledBleSessionChanges = 0;
uint32_t handledBlePeerDisconnects = 0;
bool bleSessionWrote = false;
bool blePeerClosing = false;
bool blePeerCloseTimedOut = false;
uint32_t blePeerCloseAtMs = 0;
uint32_t blePeerAttemptMs = 0;
bool bleShutdownIncomplete = false;
const char *bleLastFailure = nullptr;
int8_t bleActivePower = kBlePowerAuto;
char bleActiveName[kStoredBleNameMax + 1]{};
struct LiveProfile {
  Settings settings;
  bool running;
  bool reporting;
  bool gnssOn;
  LinkSettings radio;
};
std::optional<LiveProfile> pendingProfileRollback;
std::optional<LinkSettings> bleRestoreTarget;
uint32_t bleRowsDropped = 0;
uint32_t bleGnssDropped = 0;
uint32_t bleStallDisconnects = 0;
uint32_t usbRowsDropped = 0;
uint32_t usbGnssDropped = 0;
uint64_t eligibleSensorRows = 0;

constexpr char kBodyCsvHeader[] =
    "time_us,a_mag_g,ax_g,ay_g,az_g,g_mag_dps,gx_dps,gy_dps,gz_dps,mag_time_us,m_mag_ut,mx_ut,my_ut,mz_ut";
constexpr char kFusionCsvHeader[] =
    "time_us,roll_deg,pitch_deg,yaw_deg,moving,startup,a_mag_mps2,aN_mps2,aE_mps2,aD_mps2";
constexpr char kBarometerCsvFields[] =
    ",baro_time_us,baro_present,pressure_abs_mbar,pressure_mbar,altitude_m,baro_temp_c,baro_zeroed";
constexpr char kMotionCsvFields[] = ",v_mag_mps,vN_mps,vE_mps,vD_mps,p_mag_m,pN_m,pE_m,pD_m";
constexpr char kGnssHeader[] =
    "GNSS_FIELDS,rx_us,fix_valid,fix_type,satellites,utc,lat_deg,lon_deg,alt_msl_m,speed_mps,"
    "vel_mag_mps,vel_n_mps,vel_e_mps,vel_d_mps,hacc_m,vacc_m,sacc_mps";
constexpr char kGnssStreamPrefix[] = "# ";

bool usbDataEnabled() {
  return !calibrationCapture.exporting() && dataReporting && (settings.links.dataLinks & kDataUsb);
}

bool bleSessionReady() {
  return bleOn && bleSubscribed && !blePeerClosing && ble.isSubscribed() &&
         bleSessionChanges.load() == handledBleSessionChanges;
}

bool bleDataEnabled() {
  return dataReporting && (settings.links.dataLinks & kDataBle) &&
         bleChange == BleChange::Idle && bleSessionReady();
}

uint8_t reportingLinks() {
  return (usbSessionActive && usbDataEnabled() ? kDataUsb : 0) | (bleDataEnabled() ? kDataBle : 0);
}

size_t outputRoom(const OutputQueue &queue);
size_t outputRoom(const OutputQueue &queue) {
  return queue.capacity() - queue.available();
}

// Reserve space for a reply on each link and drop complete records separately.
void queueTelemetry(const char *row, size_t bufferSize, int length, uint8_t links,
                    uint32_t &usbDropped, uint32_t &bleDropped) {
  const size_t bytes = length > 0 ? static_cast<size_t>(length) : 0;
  if (bytes == 0 || bytes >= bufferSize) {
    ++telemetryFormatErrors;
    return;
  }
  if (links & kDataUsb) {
    if (outputRoom(usbOutput) < kUsbReplyBytes + bytes) {
      ++usbDropped;
    } else {
      usbOutput.push(row, bytes);
    }
  }
  if (links & kDataBle) {
    if (outputRoom(bleOutput) < kUsbReplyBytes + bytes) {
      ++bleDropped;
    } else {
      bleOutput.push(row, bytes);
    }
  }
}

FusionVector gyroInNed(FusionVector bodyGyro) {
  const FusionQuaternion pose = fusion.quaternion();
  // Remove the scale error from Fusion's approximate quaternion normalisation.
  const FusionQuaternion unitPose = FusionQuaternionScale(pose, 1.0f / std::sqrt(FusionQuaternionNormSquared(pose)));
  return FusionMatrixMultiply(FusionQuaternionToMatrix(unitPose), bodyGyro);
}

// Queue one complete sensor row using the selected mode's schema.
void queueSensorOutput(uint8_t links) {
  const auto &sample = acquisition.lastImuSample();
  const bool fused = modeRunsFusion(settings.mode);
  char row[kUsbRowBytes];
  int length = 0;
  const auto append = [&](const char *format, auto... values) {
    if (length < 0 || static_cast<size_t>(length) >= sizeof(row)) return;
    const int written = snprintf(row + length, sizeof(row) - length, format, values...);
    length = written < 0 ? -1 : length + written;
  };
  append("%lu", static_cast<unsigned long>(sample.timestampUs));
  if (fused) {
    const auto angles = fusion.eulerDegrees().angle;
    const auto &linear = fusion.motion().state().earthAccelerationMps2;
    append(",%.3f,%.3f,%.3f,%u,%u", angles.roll, angles.pitch, angles.yaw,
           static_cast<unsigned>(fusionMoving), static_cast<unsigned>(fusion.flags().startup));
    append(",%.5f,%.5f,%.5f,%.5f", FusionVectorNorm(linear), linear.axis.x, linear.axis.y, linear.axis.z);
  } else {
    const auto &accel = sample.accelG.axis;
    const auto &gyro = sample.gyroDps.axis;
    append(",%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f",
           FusionVectorNorm(sample.accelG), accel.x, accel.y, accel.z,
           FusionVectorNorm(sample.gyroDps), gyro.x, gyro.y, gyro.z);
    if (const auto *magnetic = acquisition.magneticAt(sample.timestampUs)) {
      const auto &field = magnetic->field;
      append(",%lu,%.3f,%.3f,%.3f,%.3f", static_cast<unsigned long>(magnetic->timestampUs),
             FusionVectorNorm(field), field.axis.x, field.axis.y, field.axis.z);
    } else {
      append("%s", ",,,,,");
    }
  }
  if (modeHasBarometer(settings.mode)) {
    const auto *baro = acquisition.recentBarometer();
    const auto pressure = baro ? barometerReadout(baro->pressurePa) : BarometerReadout{};
    append(",%lu,%u,%.3f,%.3f,%.2f,%.2f,%u", baro ? static_cast<unsigned long>(baro->timestampUs) : 0UL,
           static_cast<unsigned>(baro != nullptr), pressure.absoluteMbar, pressure.pressureMbar,
           pressure.altitudeM, baro ? baro->temperatureC : 0.0, static_cast<unsigned>(zeroPressureMbar > 0));
  }
  if (fused && settings.fusion.motionOutput) {
    const auto &motion = fusion.motion().state();
    const auto &velocity = motion.velocityMps;
    const auto &position = motion.positionM;
    append(",%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g",
           FusionVectorNorm(velocity), velocity.axis.x, velocity.axis.y, velocity.axis.z,
           FusionVectorNorm(position), position.axis.x, position.axis.y, position.axis.z);
  }
  append("%c", '\n');
  queueTelemetry(row, sizeof(row), length, links, usbRowsDropped, bleRowsDropped);
}

void formatGnssUtc(const UBX_NAV_PVT_data_t &pvt, char *utc, size_t size) {
  utc[0] = '\0';
  if (pvt.valid.bits.validDate && pvt.valid.bits.validTime) {
    snprintf(utc, size, "%04u-%02u-%02uT%02u:%02u:%02uZ", static_cast<unsigned>(pvt.year),
             static_cast<unsigned>(pvt.month), static_cast<unsigned>(pvt.day), static_cast<unsigned>(pvt.hour),
             static_cast<unsigned>(pvt.min), static_cast<unsigned>(pvt.sec));
  }
}

GnssVelocity gnssVelocityMps(const UBX_NAV_PVT_data_t &pvt) {
  return {pvt.velN / 1000.0, pvt.velE / 1000.0, pvt.velD / 1000.0};
}

// Keep navigation fields empty until a valid fix and UTC empty until validated.
int formatGnssRecord(const GnssReceiver::Status &status, char *row, size_t size) {
  const auto &pvt = status.pvt;
  const bool fix = GnssReceiver::validPosition(pvt);
  char utc[32];
  formatGnssUtc(pvt, utc, sizeof(utc));
  const int prefix = snprintf(row, size, "%sGNSS,%lu,%u,%u,%u,%s", kGnssStreamPrefix,
                              static_cast<unsigned long>(status.receivedUs),
                              static_cast<unsigned>(fix), static_cast<unsigned>(pvt.fixType),
                              static_cast<unsigned>(pvt.numSV), utc);
  if (prefix < 0 || static_cast<size_t>(prefix) >= size) return prefix;
  const size_t remaining = size - prefix;
  int count;
  if (fix) {
    const auto velocity = gnssVelocityMps(pvt);
    count = snprintf(row + prefix, remaining, ",%.7f,%.7f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                     pvt.lat / 1e7, pvt.lon / 1e7, pvt.hMSL / 1000.0, pvt.gSpeed / 1000.0,
                     velocity.magnitude(), velocity.north, velocity.east, velocity.down,
                     pvt.hAcc / 1000.0, pvt.vAcc / 1000.0, pvt.sAcc / 1000.0);
  } else {
    count = snprintf(row + prefix, remaining, ",,,,,,,,,,,\n");
  }
  return count < 0 ? count : prefix + count;
}

// GNSS records are independent of IMU rows.
void serviceGnssOutput() {
  const uint8_t links = reportingLinks();
  if (!links || !gnss.requestedOn()) return;
  static uint32_t lastCheckMs = 0;
  static uint32_t lastSequence = 0;
  const uint32_t now = millis();
  if (now - lastCheckMs < 10) return;
  lastCheckMs = now;
  const auto status = gnss.status();
  if (!status.havePvt || status.sequence == lastSequence ||
      millis() - status.receivedMs >= GnssReceiver::kPvtTimeoutMs) return;
  lastSequence = status.sequence;
  char row[kGnssRowBytes];
  const int length = formatGnssRecord(status, row, sizeof(row));
  queueTelemetry(row, sizeof(row), length, links, usbGnssDropped, bleGnssDropped);
}

unsigned probeI2c(I2cProbe &probe, const char *operation) {
  probe.operation = operation;
  probe.clockHz = Wire.getClock();
  probe.sda = gpio_get_level(static_cast<gpio_num_t>(Board::I2c::kSda));
  probe.scl = gpio_get_level(static_cast<gpio_num_t>(Board::I2c::kScl));
  if (probe.clockHz == 0) return 0;
  const uint16_t previousTimeout = Wire.getTimeOut();
  Wire.setTimeOut(kI2cDiagnosticTimeoutMs);
  unsigned acknowledgments = 0;
  for (size_t i = 0; i < sizeof(kI2cProbeAddresses); ++i) {
    Wire.beginTransmission(kI2cProbeAddresses[i]);
    probe.status[i] = Wire.endTransmission();
    if (probe.status[i] == 0) ++acknowledgments;
  }
  Wire.setTimeOut(previousTimeout);
  return acknowledgments;
}

bool startFusion(const Settings &requested) {
  UUtzinger_Fusion::Settings config;
  config.sampleRateHz = imuRateHz(requested);
  config.gyroRangeDps = kGyroRanges[requested.gyroRange];
  config.maxMagAgeUs = kMaxMagAgePeriods * magPeriodUs(requested);
  fusionMoving = false;
  fusionReady = fusion.begin(config) && fusion.motion().setLocalGravity(requested.gravityMps2);
  return fusionReady;
}

constexpr int kReplyText = -1;

// The reply buffer belongs to the issuing link. Leave the logger's default
// sink attached to the background diagnostic queue.
void replyLine(Print &output, int level, const char *format, ...) {
  if (level != kReplyText && logGetLevel() > level) return;
  const char *label = level == kReplyText ? "#" :
                      level == LOG_LEVEL_INFO ? "INFO" : level == LOG_LEVEL_WARN ? "WARN" : "ERROR";
  va_list args;
  va_start(args, format);
  logVPrintLevellnTo(output, label, format, args);
  va_end(args);
}

void printTelemetryHeaders(Print &output) {
  const bool hasSensors = modeHasMotionSensors(settings.mode);
  if (hasSensors) {
    const bool fused = modeRunsFusion(settings.mode);
    replyLine(output, kReplyText, "%s%s%s", fused ? kFusionCsvHeader : kBodyCsvHeader,
              modeHasBarometer(settings.mode) ? kBarometerCsvFields : "",
              fused && settings.fusion.motionOutput ? kMotionCsvFields : "");
  }
  const bool hasGnss = settings.mode == MeasurementMode::Off ? gnss.requestedOn() : settings.gnssEnabled;
  if (hasGnss) replyLine(output, kReplyText, "%s", kGnssHeader);
  if (!hasSensors && !hasGnss) replyLine(output, kReplyText, "No telemetry fields in the current configuration.");
}

bool recoverSharedI2c(const Settings &motion, bool wantMotion, bool wantBarometer,
                      Print &output, bool reportReleasedPins);

// Restart the sensors after a profile change and reinitialize Fusion when requested.
bool startMotion(const Settings &requested, Print &output, bool allowBusRecovery = true) {
  acquisition.stop();
  imuHealth = {};
  magHealth = {};
  imuHealth.previous = imuCounts(acquisition.stats());
  magHealth.previous = magCounts(acquisition.stats());
  fusionReady = false;
  fusionMoving = false;
  const uint32_t imuHz = imuRateHz(requested);
  const uint32_t magneticPeriodUs = magPeriodUs(requested);
  auto imu = UUtzinger_BMI323::defaultSampling();
  imu.accel.odr = imu.gyro.odr = requested.imuOdr;
  imu.accel.range = requested.accelRange;
  imu.gyro.range = requested.gyroRange;
  imu.accel.acc_mode = requested.accelMode;
  imu.gyro.gyr_mode = requested.gyroMode;
  imu.accel.avg_num = requested.accelAverage;
  imu.gyro.avg_num = requested.gyroAverage;
  imu.accel.bwp = requested.accelBandwidth;
  imu.gyro.bwp = requested.gyroBandwidth;
  const SensorSampling sampling{
    imu,
    static_cast<bmm350_data_rates>(requested.magOdr),
    static_cast<bmm350_performance_parameters>(requested.magAverage),
    1000000U / imuHz,
    magneticPeriodUs,
    kMaxMagAgePeriods * magneticPeriodUs
  };
  const SensorCalibration calibration = requested.fusion.useCalibration ?
                                        requested.fusion.calibration : SensorCalibration{};
  bool ready = acquisition.begin(Wire, calibration, sampling);
  if (!ready && allowBusRecovery &&
      (acquisition.failedStatus() == BMI3_E_COM_FAIL || acquisition.failedStatus() == BMM350_E_COM_FAIL)) {
    const char *operation = acquisition.failedOperation();
    const bool anyAck = probeI2c(lastI2cFailureProbe, operation) != 0;
    replyLine(output, LOG_LEVEL_WARN, "Motion setup failed at %s (status %d). Retrying once%s.", operation,
              acquisition.failedStatus(), anyAck ? "" : " after restarting I2C");
    delay(kMotionSetupRetryMs);
    if (!anyAck) return recoverSharedI2c(requested, true, acquisition.isBarometerReady(), output, false);
    acquisition.stop();
    ready = acquisition.begin(Wire, calibration, sampling);
    if (ready) replyLine(output, LOG_LEVEL_INFO, "BMI323/BMM350 setup recovered on retry.");
    else probeI2c(lastI2cFailureProbe, acquisition.failedOperation());
  }
  const bool wantFusion = modeRunsFusion(requested.mode);
  if (wantFusion && acquisition.isImuReady()) startFusion(requested);
  return ready && (!wantFusion || fusionReady);
}

// Preserve the previous profile and try to restore acquisition if a hardware
// write or readback fails. None of these operations write to NVS.
bool applySettings(const Settings &requested, Print &output, SetupFailure *rejected = nullptr) {
  if (!validSettings(requested)) {
    replyLine(output, LOG_LEVEL_ERROR, "Invalid settings combination. Send ? for choices.");
    return false;
  }
  const uint32_t previousClock = i2cClockHz(settings);
  if (!acquisition.setBusClock(Wire, i2cClockHz(requested))) {
    if (rejected) *rejected = {"I2C clock change", 0};
    lastRejectedChange = {"I2C clock change", 0};
    if (!acquisition.isBusClockConfirmed()) lastRollbackFailure = {"restore I2C clock", 0};
    replyLine(output, LOG_LEVEL_ERROR, "I2C clock change failed. Send i for status.");
    return false;
  }
  if (measurementRunning && modeHasMotionSensors(requested.mode) && !startMotion(requested, output)) {
    const char *operation = acquisition.isReady() ? "Fusion initialization" : acquisition.failedOperation();
    if (rejected) *rejected = {operation, acquisition.failedStatus()};
    lastRejectedChange = {operation, acquisition.failedStatus()};
    replyLine(output, LOG_LEVEL_ERROR, "Settings rejected at %s (status %d).", operation, acquisition.failedStatus());
    if (!acquisition.setBusClock(Wire, previousClock)) {
      lastRollbackFailure = {"restore I2C clock", 0};
      replyLine(output, LOG_LEVEL_ERROR, "Previous I2C clock could not be restored. Send i for status.");
    }
    if (!startMotion(settings, output)) {
      lastRollbackFailure = {acquisition.isReady() ? "restore Fusion" : acquisition.failedOperation(),
                             acquisition.failedStatus()};
      replyLine(output, LOG_LEVEL_ERROR, "Previous profile could not be restarted. Send i for status.");
    } else {
      replyLine(output, LOG_LEVEL_INFO, "Previous settings restored.");
    }
    return false;
  }
  // A learned offset from the old gyro calibration is in a different frame or scale.
  const UUtzinger_InertialCalibration identity{};
  const auto &currentGyro = settings.fusion.useCalibration ? settings.fusion.calibration.gyroCalibration : identity;
  const auto &requestedGyro = requested.fusion.useCalibration ? requested.fusion.calibration.gyroCalibration : identity;
  if (fusionReady && std::memcmp(&currentGyro, &requestedGyro, sizeof(currentGyro)) != 0) fusion.resetGyroBias();
  settings = requested;
  return true;
}

bool localMeasurementReady(MeasurementMode mode) {
  return (!modeHasMotionSensors(mode) || acquisition.isReady()) &&
         (!modeRunsFusion(mode) || fusionReady) &&
         (!modeHasBarometer(mode) || acquisition.isBarometerReady());
}

bool startBarometer(BarometerPreset preset, Print &output) {
  baroHealth = {};
  baroHealth.previous = baroCounts(acquisition.stats());
  const auto &profile = barometerProfile(preset);
  acquisition.beginBarometer(Wire, profile.sampling);
  if (acquisition.isBarometerReady()) return true;
  replyLine(output, LOG_LEVEL_ERROR, "BMP581 %s setup failed at %s (status %d).",
                profile.name, acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus());
  return false;
}

// Apply the selected local acquisition state. GNSS has its own asynchronous worker.
bool applyLocalMeasurement(Print &output, bool startMissingSensors) {
  const bool wantMotionSensors = measurementRunning && modeHasMotionSensors(settings.mode);
  const bool wantFusion = measurementRunning && modeRunsFusion(settings.mode);
  const bool wantBarometer = measurementRunning && modeHasBarometer(settings.mode);
  if (!wantFusion) {
    fusionReady = false;
    fusionMoving = false;
  }
  if (!wantMotionSensors) {
    acquisition.stop();
  } else if (startMissingSensors && !acquisition.isReady()) {
    startMotion(settings, output);
    if (!acquisition.isReady()) {
      replyLine(output, LOG_LEVEL_ERROR, "Body sensors unavailable at %s (status %d). Send i for details.",
                    acquisition.failedOperation(), acquisition.failedStatus());
    }
  } else if (wantFusion && acquisition.isReady() && !fusionReady) {
    startFusion(settings);
  }
  if (wantFusion && acquisition.isReady() && !fusionReady) {
    replyLine(output, LOG_LEVEL_ERROR, "Fusion initialization failed. Send i for details.");
  }

  if (wantBarometer && !acquisition.isBarometerReady()) {
    startBarometer(settings.barometerPreset, output);
  } else if (!wantBarometer && acquisition.isBarometerReady()) {
    acquisition.stopBarometer();
    if (const char *operation = acquisition.failedBarometerOperation()) {
      replyLine(output, LOG_LEVEL_ERROR, "BMP581 failed to %s (status %d).", operation, acquisition.barometerSetupStatus());
      return false;
    }
  }
  return !measurementRunning || localMeasurementReady(settings.mode);
}

bool recoverSharedI2c(const Settings &motion, bool wantMotion, bool wantBarometer,
                      Print &output, bool reportReleasedPins) {
  auto &result = lastI2cRecovery;
  const uint32_t attempts = result.attempts + 1;
  result = {};
  result.attempts = attempts;
  result.motionRequested = wantMotion;
  result.barometerRequested = wantBarometer;
  acquisition.stop();
  acquisition.stopBarometer();
  fusionReady = false;
  panel.resetBusState();
  SensorAcquisition::ReleasedBusLevels released;
  result.reopened = acquisition.restartBus(Wire, reportReleasedPins ? &released : nullptr);
  if (released.sampled) {
    replyLine(output, LOG_LEVEL_INFO, "I2C with controller released: SDA=%u SCL=%u",
              static_cast<unsigned>(released.sda), static_cast<unsigned>(released.scl));
  }
  if (!result.reopened) {
    replyLine(output, LOG_LEVEL_ERROR, "I2C controller restart failed. Send i for status.");
    return false;
  }
  result.clockHz = Wire.getClock();
  if (wantMotion) {
    result.motionReady = startMotion(motion, output, false);
    if (!result.motionReady) {
      result.motionFailure = {acquisition.isReady() ? "Fusion initialization" : acquisition.failedOperation(),
                              acquisition.failedStatus()};
    }
  }
  if (wantBarometer) {
    result.barometerReady = startBarometer(settings.barometerPreset, output);
    if (!result.barometerReady)
      result.barometerFailure = {acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus()};
  }
  panel.beginBattery();
  panel.beginDisplay(result.clockHz);
  replyLine(output, LOG_LEVEL_INFO, "I2C controller reopened at %lu Hz. Send i for peripheral results.",
            static_cast<unsigned long>(result.clockHz));
  return wantMotion ? result.motionReady : !wantBarometer || result.barometerReady;
}

bool setMeasurementGnss(bool on, Print &output) {
  if (gnss.requestedOn() == on || gnss.requestPower(on)) return true;
  replyLine(output, LOG_LEVEL_ERROR, on ? "Could not request GNSS power-on." : "Could not request GNSS power-off.");
  return false;
}

// Applies the motion thresholds and requires a quiet interval before declaring stillness.
bool detectMotion(uint32_t timeUs, FusionVector gyroDps, FusionVector accelG) {
  static uint32_t lastMovingUs = 0;
  static bool moving = false;
  if (fusion.flags().startup) {
    moving = false;
    return false;
  }

  // Use the previous orientation to estimate gravity in the body frame.
  const FusionMatrix bodyToNed = FusionQuaternionToMatrix(fusion.quaternion());
  const FusionVector downInBody{{bodyToNed.element.zx, bodyToNed.element.zy, bodyToNed.element.zz}};
  const float gravityG = settings.gravityMps2 / UUtzinger_Motion::kStandardGravity;
  const FusionVector linearG = FusionVectorAdd(accelG, FusionVectorScale(downInBody, gravityG));
  const auto &limits = settings.stillness;
  if (FusionVectorNormSquared(gyroDps) > limits.gyroDps * limits.gyroDps ||
      FusionVectorNormSquared(linearG) > limits.accelG * limits.accelG) {
    lastMovingUs = timeUs;
    moving = true;
  } else if (moving && timeUs - lastMovingUs >= limits.quietMs * 1000UL) {
    moving = false;
  }
  return moving;
}

// Update attitude and motion once for each fresh paired IMU sample.
bool updateFusion() {
  const auto &sample = acquisition.lastImuSample();
  const bool moving = detectMotion(sample.timestampUs, sample.gyroDps, sample.accelG);
  const auto *magnetic = settings.fusion.useMagnetometer ? acquisition.magneticAt(sample.timestampUs) : nullptr;
  const auto result = fusion.update(sample.timestampUs, sample.gyroDps, sample.accelG, moving, magnetic);
  if (result == UUtzinger_Fusion::UpdateResult::ResumedAfterGap) {
    fusionMoving = moving;
    ++fusionGaps;
  } else if (result != UUtzinger_Fusion::UpdateResult::Updated) {
    ++fusionSkipped;
    if (result == UUtzinger_Fusion::UpdateResult::DuplicateTimestamp) ++fusionDuplicateTimestamps;
    else ++fusionInvalidSamples;
  } else {
    fusionMoving = moving;
    if (settings.fusion.useMagnetometer && !fusion.hasFreshMagnetometer()) ++fusionMagMissing;
  }
  return result == UUtzinger_Fusion::UpdateResult::Updated;
}

// Each transport keeps its own partial command and a bounded read budget.
constexpr size_t kCommandBufferSize = 192;
constexpr size_t kCommandBytesPerPass = 64;

using CommandReader = LineReader<kCommandBufferSize>;
CommandReader usbReader;
CommandReader bleReader;
bool rebootPending = false;
uint32_t rebootRequestedMs = 0;
bool reportingBeforeReboot = false;
bool gnssBeforeReboot = false;
bool sleepPending = false;
bool sleepPeripheralsPrepared = false;
bool lowBatterySleep = false;
struct PeripheralSleepReport {
  bool attempted;
  SensorAcquisition::SleepStatus sensors;
  bool gaugeFailed;
  bool oledFailed;
  int oledError;
  bool busReleaseFailed;
  bool railHoldFailed;
  bool gnssTimedOut;
  bool bleTimedOut;
};
RTC_DATA_ATTR PeripheralSleepReport lastPeripheralSleep{};
const char *lastSleepCancellation = nullptr;
bool batteryStartupBlocked = false;
RTC_DATA_ATTR bool lowBatteryWakeLock = false;
uint32_t sleepRequestedMs = 0;
bool reportingBeforeSleep = false;
bool gnssBeforeSleep = false;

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
      atLineStart = true;
    }

    size_t write(uint8_t byte) override { return write(&byte, 1); }

    size_t write(const uint8_t *data, size_t length) override {
      if (!prefixLines) return append(data, length);
      for (size_t i = 0; i < length; ++i) {
        if (atLineStart && !append(reinterpret_cast<const uint8_t *>(kReplyPrefix), sizeof(kReplyPrefix) - 1)) return i;
        if (!append(data + i, 1)) return i;
        atLineStart = data[i] == '\n';
      }
      return length;
    }

    void printBleStats(BLESerial &serial) {
      prefixLines = true;
      serial.printStats(*this);
      prefixLines = false;
    }

    void enqueue(OutputQueue &queue) {
      auto &drops = &queue == &usbOutput ? usbReplyDrops : bleReplyDrops;
      if (overflow) {
        ++drops;
        clear();
        replyLine(*this, LOG_LEVEL_ERROR, "Command reply too long.");
      }
      if (used && (outputRoom(queue) < used || queue.push(buffer, used) != used)) ++drops;
    }

private:
    size_t append(const uint8_t *data, size_t length) {
      if (overflow || length > sizeof(buffer) - used) {
        overflow = true;
        return 0;
      }
      memcpy(buffer + used, data, length);
      used += length;
      return length;
    }

    char buffer[kUsbReplyBytes];
    size_t used = 0;
    bool overflow = false;
    bool prefixLines = false;
    bool atLineStart = true;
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
          if (!discard && used > 0) {
            line.text[used++] = '\n';
            line.length = used;
            if (!lines.push(line)) ++dropped;
          } else if (discard) {
            ++dropped;
          }
          used = 0;
          discard = false;
        } else if (data[i] != '\r') {
          if (used < sizeof(line.text) - 1) line.text[used++] = static_cast<char>(data[i]);
          else discard = true;
        }
      }
      portEXIT_CRITICAL(&lock);
      return length;
    }

    bool hasRoom() const { return lines.available() < lines.capacity(); }

    uint32_t droppedLines() {
      portENTER_CRITICAL(&lock);
      const uint32_t count = dropped;
      portEXIT_CRITICAL(&lock);
      return count;
    }

    void drain() {
      Line next;
      if (lines.peek(next) && outputRoom(usbOutput) >= kUsbReplyBytes + next.length) {
        usbOutput.push(next.text, next.length);
        lines.consume();
      }
    }

    void resetSession() {
      portENTER_CRITICAL(&lock);
      lines.clear();
      used = 0;
      discard = false;
      portEXIT_CRITICAL(&lock);
    }

private:
    struct Line {
      char text[300];
      size_t length = 0;
    };
    Line line{};
    size_t used = 0;
    bool discard = false;
    uint32_t dropped = 0;
    portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    RingBuffer<Line, 8> lines;
};

DiagnosticQueue firmwareDiagnostics;
DiagnosticQueue bleDiagnostics;

// A sensor is stale after four expected periods, with a 250 ms minimum.
// Require a quiet second with fresh samples before reporting recovery.
void checkSensorHealth(SensorHealth &health, const char *name, SensorCounts counts,
                       int8_t lastError, uint32_t periodUs, uint32_t now);
void checkSensorHealth(SensorHealth &health, const char *name, SensorCounts counts,
                       int8_t lastError, uint32_t periodUs, uint32_t now) {
  if (!health.active) {
    health.active = true;
    health.lastEdgeMs = health.lastSampleMs = health.rateStartedMs = now;
    health.rateStartSamples = health.previous.samples;
  }
  if (counts.edges != health.previous.edges) health.lastEdgeMs = now;
  if (counts.samples != health.previous.samples) {
    health.lastSampleMs = now;
    health.haveSample = true;
    health.sampleAfterIssue = true;
  }
  const uint32_t rateWindowMs = now - health.rateStartedMs;
  if (rateWindowMs >= 1000) {
    health.observedHz = 1000.0f * (counts.samples - health.rateStartSamples) / rateWindowMs;
    health.rateStartedMs = now;
    health.rateStartSamples = counts.samples;
    health.rateMeasured = true;
    health.rateWindowMs = rateWindowMs;
  }

  const uint32_t fourPeriodsMs = (4 * periodUs + 999) / 1000;
  const uint32_t timeoutMs = fourPeriodsMs > kMinimumSampleTimeoutMs ? fourPeriodsMs : kMinimumSampleTimeoutMs;
  const bool stale = now - health.lastSampleMs >= timeoutMs;
  const char *issue = nullptr;
  if (counts.errors != health.previous.errors) {
    issue = "driver read error";
  } else if (stale) {
    issue = now - health.lastEdgeMs >= timeoutMs ? "no data-ready edges" : "no timely samples";
  } else if (counts.missed != health.previous.missed) {
    issue = "missed data-ready samples";
  }
  health.previous = counts;
  if (issue) {
    health.fault = issue;
    health.lastIssueMs = now;
    health.sampleAfterIssue = false;
  }
  if (!health.fault) return;
  if (health.sampleAfterIssue && !stale && now - health.lastIssueMs >= kDiagnosticRecoveryMs) {
    if (health.warningSent && logGetLevel() <= LOG_LEVEL_INFO) {
      if (!Serial || !firmwareDiagnostics.hasRoom()) return;
      LOGI("%s recovered", name);
    }
    health.fault = nullptr;
    health.warningSent = false;
  } else if (logGetLevel() <= LOG_LEVEL_WARN && Serial && firmwareDiagnostics.hasRoom() &&
             (health.lastWarningMs == 0 || now - health.lastWarningMs >= kDiagnosticWarningIntervalMs)) {
    LOGW("%s %s, %lu missed, %lu read errors (last %d)", name, health.fault,
         static_cast<unsigned long>(counts.missed), static_cast<unsigned long>(counts.errors), lastError);
    health.warningSent = true;
    health.lastWarningMs = now ? now : 1;
  }
}

// Run diagnostics after acquisition so only the foreground reads these counters.
void serviceSensorDiagnostics() {
  const uint32_t now = millis();
  const auto &stats = acquisition.stats();
  const bool motion = measurementRunning && modeHasMotionSensors(settings.mode);
  if (motion && acquisition.isImuReady()) {
    checkSensorHealth(imuHealth, "BMI323", imuCounts(stats), stats.lastImuError,
                      1000000UL / imuRateHz(settings), now);
  }
  if (motion && acquisition.isMagnetometerReady()) {
    checkSensorHealth(magHealth, "BMM350", magCounts(stats), stats.lastMagError, magPeriodUs(settings), now);
  }
  if (acquisition.isBarometerReady()) {
    checkSensorHealth(baroHealth, "BMP581", baroCounts(stats), stats.lastBaroError,
                      barometerProfile(settings.barometerPreset).sampling.periodUs(), now);
  }
}

const char *bleModeName(uint8_t mode) {
  static constexpr const char *names[] = {"Fast", "LowPower", "LongRange", "Balanced"};
  return names[mode];
}

void recordBleFailure(const char *message) {
  bleLastFailure = message;
  LOGE("%s", message);
}

bool applyBlePower(int8_t power) {
  if (!NimBLEDevice::setPower(power, PWR_ALL)) {
    recordBleFailure("BLE transmit power change failed.");
    return false;
  }
  bleActivePower = power;
  return true;
}

bool startBle(const LinkSettings *radio = nullptr) {
  if (bleOn) return true;
  if (bleShutdownIncomplete) {
    recordBleFailure("BLE shutdown incomplete. Reboot before starting BLE.");
    return false;
  }
  static constexpr BLESerial::Mode modes[] = {BLESerial::Mode::Fast, BLESerial::Mode::LowPower,
                                             BLESerial::Mode::LongRange, BLESerial::Mode::Balanced};
  // Session cleanup and notification submissions share the foreground owner.
  ble.setPumpMode(BLESerial::PumpMode::Polling);
  ble.setDiagnosticOutput(bleDiagnostics);
  ble.setOnClientDisconnect([](const std::string &, uint16_t) {
    ++blePeerDisconnects;
    ++bleSessionChanges;
  });
  ble.setOnSubscribeChanged([](bool subscribed) { if (!subscribed) ++bleSessionChanges; });
  const auto &target = radio ? *radio : settings.links;
  bleOn = ble.begin(modes[target.bleMode], target.bleName, BLESerial::Security::None);
  if (!bleOn) {
    // BLESerial releases partial initialization before returning failure.
    bleShutdownIncomplete = NimBLEDevice::isInitialized();
    recordBleFailure("BLE start failed. USB is available.");
    return false;
  }
  bleActivePower = kBlePowerAuto;
  memcpy(bleActiveName, target.bleName, sizeof(bleActiveName));
  LOGI("BLE advertising as %s.", bleActiveName);
  return target.blePower == kBlePowerAuto || applyBlePower(target.blePower);
}

void clearBleSession() {
  bleOutput.clear();
  bleReader.reset();
}

void discardBleInput(size_t limit) {
  uint8_t discarded[kCommandBytesPerPass];
  while (limit) {
    const int count = ble.read(discarded, std::min(limit, sizeof(discarded)));
    if (count <= 0) return;
    limit -= count;
  }
}

void requestBlePeerClose() {
  if (blePeerClosing) return;
  blePeerClosing = true;
  blePeerCloseTimedOut = false;
  blePeerCloseAtMs = blePeerAttemptMs = millis();
  if (!ble.disconnectClient()) recordBleFailure("BLE peer disconnect request failed. Retrying.");
}

void refreshBleSession() {
  if (!bleOn) return;
  const uint32_t changes = bleSessionChanges.load();
  if (changes != handledBleSessionChanges || (bleSubscribed && !ble.isSubscribed())) {
    handledBleSessionChanges = changes;
    const uint32_t disconnects = blePeerDisconnects.load();
    const bool peerDisconnected = disconnects != handledBlePeerDisconnects;
    handledBlePeerDisconnects = disconnects;
    clearBleSession();
    discardBleInput(ble.getRxUsed());
    ble.discardPendingTx();
    if (peerDisconnected) {
      blePeerClosing = false;
    } else if (bleSessionWrote && ble.isConnected()) {
      // The controller can retain accepted notifications past unsubscribe.
      requestBlePeerClose();
    }
    bleSessionWrote = false;
  }
  bleSubscribed = ble.isSubscribed();
  if (!bleSubscribed || blePeerClosing) discardBleInput(kCommandBytesPerPass);

  const uint32_t now = millis();
  if (blePeerClosing) {
    if (!blePeerCloseTimedOut && now - blePeerCloseAtMs >= kBlePeerCloseMs) {
      blePeerCloseTimedOut = true;
      recordBleFailure("BLE peer disconnect timed out. Waiting for the connection to close.");
    }
    if (now - blePeerAttemptMs >= kBlePeerRetryMs) {
      blePeerAttemptMs = now;
      ble.disconnectClient();
    }
  }
}

void scheduleBleChange(CommandSource source) {
  if (bleChange == BleChange::ClosePeer) return;
  bleReplySource = source;
  bleChange = BleChange::DrainReply;
  bleChangeAtMs = bleReplyBusyMs = millis();
}

void cancelSleep(const char *message);
void rollbackPendingProfile();

void cancelBleChange(const char *message) {
  recordBleFailure(message);
  bleChange = BleChange::Idle;
  if (pendingProfileRollback) {
    rollbackPendingProfile();
  } else if (bleRestoreTarget) {
    lastRollbackFailure = {"restore prior BLE radio", 0};
    bleRestoreTarget.reset();
  } else if (bleOn && !lowBatterySleep) {
    settings.links.bleEnabled = true;
    settings.links.bleMode = static_cast<uint8_t>(ble.getMode());
    settings.links.blePower = bleActivePower;
  }
  if (rebootPending) {
    rebootPending = false;
    dataReporting = reportingBeforeReboot;
    if (gnssBeforeReboot && !gnss.requestPower(true)) LOGE("Could not restore GNSS after canceled reboot.");
  }
  if (sleepPending && !lowBatterySleep) cancelSleep(message);
}

void serviceBleChange() {
  if (bleChange == BleChange::Idle) return;
  const uint32_t now = millis();
  if (bleChange == BleChange::DrainReply) {
    const bool replyingOverBle = bleReplySource == CommandSource::Ble && bleSessionReady();
    const bool waiting = bleReplySource == CommandSource::Usb
                           ? Serial && usbOutput.available()
                           : replyingOverBle && (bleOutput.available() || ble.getTxUsed());
    if (waiting) bleReplyBusyMs = now;
    // Queue drain indicates host submission. Allow time for the ATT write
    // response and the last notification to reach the peer before terminating.
    const uint32_t settleMs = std::clamp<uint32_t>((ble.getWindowBaselineUs() + 499) / 500, 50, 250);
    if (now - bleChangeAtMs < kBleReplyDrainMs &&
        (waiting || (replyingOverBle && now - bleReplyBusyMs < settleMs))) return;
    if (waiting) recordBleFailure("BLE radio change reply drain timed out.");
    bleChange = BleChange::ClosePeer;
    bleChangeAtMs = now;
  }

  if (bleOn && (ble.isConnected() || blePeerClosing)) {
    requestBlePeerClose();
    if (now - bleChangeAtMs >= kBlePeerCloseMs) {
      cancelBleChange("BLE radio change canceled: peer did not disconnect.");
    }
    return;
  }

  if (bleOn) {
    // Run full shutdown in the foreground, after the peer-close callback.
    ble.end();
    bleOn = bleSubscribed = false;
    clearBleSession();
    handledBleSessionChanges = bleSessionChanges.load();
    handledBlePeerDisconnects = blePeerDisconnects.load();
    bleSessionWrote = false;
    bleShutdownIncomplete = NimBLEDevice::isInitialized();
    if (bleShutdownIncomplete) {
      cancelBleChange("BLE host shutdown incomplete. Use USB to reboot before restarting BLE.");
      return;
    }
  }
  bleChange = BleChange::Idle;
  if (rebootPending) {
    rebootRequestedMs = millis();
    if (!gnss.requestPower(false)) {
      cancelBleChange("Reboot canceled. GNSS shutdown request failed.");
      if (settings.links.bleEnabled) startBle();
    }
  } else if (!sleepPending) {
    if (bleRestoreTarget) {
      if (bleRestoreTarget->bleEnabled && !startBle(&*bleRestoreTarget))
        lastRollbackFailure = {"restore prior BLE radio", 0};
      bleRestoreTarget.reset();
    } else if (settings.links.bleEnabled && !startBle() && pendingProfileRollback) {
      const LinkSettings previousRadio = pendingProfileRollback->radio;
      rollbackPendingProfile();
      if (bleOn) {
        bleRestoreTarget = previousRadio;
        scheduleBleChange(CommandSource::Usb);
      } else if (previousRadio.bleEnabled && !startBle(&previousRadio)) {
        lastRollbackFailure = {"restore prior BLE radio", 0};
      }
    }
  }
  pendingProfileRollback.reset();
}

void checkBleProgress() {
  static uint32_t previousBytes = 0;
  static uint32_t progressAtMs = 0;
  static uint32_t watchedSession = 0;
  static bool watching = false;
  if (!bleOn) {
    watching = false;
    return;
  }
  const uint32_t now = millis();
  const uint32_t sent = ble.getBytesTx();
  const bool queued = bleOutput.available() != 0 || ble.getTxUsed() != 0;
  const bool watch = bleSessionReady() && bleChange == BleChange::Idle && queued;
  if (!watch || !watching || sent != previousBytes || watchedSession != handledBleSessionChanges) {
    progressAtMs = now;
  } else if (now - progressAtMs >= kBleStallMs) {
    ++bleStallDisconnects;
    progressAtMs = now;
    LOGW("BLE transmit stalled. Disconnecting the peer.");
    clearBleSession();
    discardBleInput(ble.getRxUsed());
    ble.discardPendingTx();
    requestBlePeerClose();
  }
  previousBytes = sent;
  watching = watch;
  watchedSession = handledBleSessionChanges;
}

bool profileNeedsBleTransition(const LinkSettings &next) {
  return bleOn != static_cast<bool>(next.bleEnabled) ||
         (bleOn && (next.bleMode != static_cast<uint8_t>(ble.getMode()) ||
                    strcmp(next.bleName, bleActiveName) != 0 ||
                    (next.blePower == kBlePowerAuto && bleActivePower != kBlePowerAuto)));
}

void printHelp(Print &output) {
  replyLine(output, kReplyText, "%s", kHelpBorder);
  replyLine(output, kReplyText, "| %-56s %22s |", "MediBrick Activity v2 Firmware", kFirmwareVersion);
  replyLine(output, kReplyText, "%s", kHelpBorder);
  for (const auto &line : kHelpRows) replyLine(output, kReplyText, "%s", line);
}

void printCoefficients(Print &output, const char *command, const float *values, size_t count) {
  output.printf("[#] %s", command);
  for (size_t i = 0; i < count; ++i) {
    output.printf(i == 0 ? "%.9g" : ",%.9g", values[i]);
  }
  output.println();
}

void printFusionSettings(const Settings &profile, Print &output) {
  const auto &config = profile.fusion;
  const auto &calibration = config.calibration;
  output.printf("[#] Fusion magnetic input %s (%s). Sensor calibration %s (%s). Motion output %s (T%u).\n",
                config.useMagnetometer ? "on" : "off", config.useMagnetometer ? "FM" : "Fm",
                config.useCalibration ? "on" : "off", config.useCalibration ? "FC" : "Fc",
                config.motionOutput ? "on" : "off", static_cast<unsigned>(config.motionOutput));
  output.printf("[#] Local gravity %.7f m/s^2. Fgr%.7f\n", profile.gravityMps2, profile.gravityMps2);
  printCoefficients(output, "Fao", calibration.accelCalibration.offset.array, 3);
  printCoefficients(output, "Fas", calibration.accelCalibration.sensitivity.array, 3);
  printCoefficients(output, "Fgo", calibration.gyroCalibration.offset.array, 3);
  printCoefficients(output, "Fgs", calibration.gyroCalibration.sensitivity.array, 3);
  printCoefficients(output, "Fmo", calibration.magCalibration.hardIron.array, 3);
  printCoefficients(output, "Fms", calibration.magCalibration.sensitivity.array, 3);
  printCoefficients(output, "Fmm", calibration.magCalibration.softIron.array, 9);
  printCoefficients(output, "Fmr", calibration.magCalibration.misalignment.array, 9);
}

void printStillnessSettings(const StillnessSettings &s, Print &output) {
  output.printf("[#] Stillness residual g, gyro deg/s, quiet ms. Ts%.6g,%.6g,%lu\n",
                s.accelG, s.gyroDps, static_cast<unsigned long>(s.quietMs));
}

void printBarometerProfile(BarometerPreset preset, Print &output) {
  const auto &profile = barometerProfile(preset);
  const auto &sampling = profile.sampling;
  output.printf("[#] BMP581 Qm%u %s, %u Hz, pressure OSR %ux, temperature OSR %ux, pressure IIR %s.\n",
                static_cast<unsigned>(preset), profile.name, static_cast<unsigned>(sampling.rateHz),
                1U << sampling.pressureOsr, 1U << sampling.temperatureOsr,
                sampling.pressureIir == BMP5_IIR_FILTER_BYPASS ? "off" : "coefficient 3");
}

void printSettings(const Settings &s, Print &output) {
  output.printf("[#] Measurement m%u %s. Autostart A%u.\n", static_cast<unsigned>(s.mode),
                measurementModeName(s.mode), static_cast<unsigned>(s.autostart));
  output.printf("[#] Host serial Ls%lu. I2C %lu kHz (%s).\n",
                static_cast<unsigned long>(s.hostSerialBaud),
                static_cast<unsigned long>(i2cClockHz(s) / 1000), s.fastI2c ? "LI" : "Li");
  output.printf("[#] OLED contrast Oc%u\n", static_cast<unsigned>(s.oledContrast));
  printBarometerProfile(s.barometerPreset, output);
  output.printf("[#] BMI323 rate %lu Hz. R%lu\n",
                static_cast<unsigned long>(imuRateHz(s)), static_cast<unsigned long>(imuRateHz(s)));
  output.printf("[#] Accel g, average, mode, bandwidth divisor. Ia%u,%u,%u,%u\n",
                2U << s.accelRange, 1U << s.accelAverage, static_cast<unsigned>(s.accelMode),
                2U << s.accelBandwidth);
  output.printf("[#] Gyro dps, average, mode, bandwidth divisor. Ig%u,%u,%u,%u\n",
                static_cast<unsigned>(kGyroRanges[s.gyroRange]), 1U << s.gyroAverage,
                static_cast<unsigned>(s.gyroMode), 2U << s.gyroBandwidth);
  output.printf("[#] BMM350 Hz, average. Mr%.6g,%u\n", 1000000.0 / magPeriodUs(s), 1U << s.magAverage);
  output.printf("[#] GNSS profile G%u.\n", static_cast<unsigned>(s.gnssEnabled));
  output.printf("[#] GNSS requested update rate %u Hz. Gr%u\n", static_cast<unsigned>(s.gnssRateHz),
                static_cast<unsigned>(s.gnssRateHz));
  printFusionSettings(s, output);
  printStillnessSettings(s.stillness, output);
  output.printf("[#] Data links selected USB %s, BLE %s\n",
                s.links.dataLinks & kDataUsb ? "on" : "off", s.links.dataLinks & kDataBle ? "on" : "off");
  output.printf("[#] Sensor decimation Lsa%u, Lba%u. Payload estimates in bytes/s Lsu%lu, Lbu%lu\n",
                s.links.usbDecimation, s.bleDecimation,
                static_cast<unsigned long>(s.usbPayloadBps), static_cast<unsigned long>(s.blePayloadBps));
  output.printf("[#] Nominal sensor rows/s with acquisition active: USB %.2f, BLE %.2f\n",
                static_cast<double>(imuRateHz(s)) / s.links.usbDecimation,
                static_cast<double>(imuRateHz(s)) / s.bleDecimation);
  output.printf("[#] BLE at boot %s (%s). Mode %s (Lbm%u). Log level l%u\n",
                s.links.bleEnabled ? "on" : "off", s.links.bleEnabled ? "LB" : "Lb",
                bleModeName(s.links.bleMode), s.links.bleMode, s.links.logLevel);
  output.printf("[#] BLE name Lbn%s\n", s.links.bleName);
  if (s.links.blePower == kBlePowerAuto) output.println("[#] BLE transmit power Lbpd (mode default)");
  else output.printf("[#] BLE transmit power in dBm Lbp%d\n", s.links.blePower);
}

// Parse exactly the requested number of comma-separated values.
bool parseSettingsValues(const char *input, double *values, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    char *end = nullptr;
    errno = 0;
    values[i] = strtod(input, &end);
    if (end == input || errno == ERANGE || !std::isfinite(values[i])) return false;
    while (*end == ' ' || *end == '\t') ++end;
    if (i == count - 1) return *end == '\0';
    if (*end != ',') return false;
    input = end + 1;
  }
  return false;
}

bool editFusionSettings(const char *command, Settings &profile) {
  auto &next = profile.fusion;
  if (strncmp(command, "Fgr", 3) == 0) {
    double gravity;
    if (!parseSettingsValues(command + 3, &gravity, 1) || !validLocalGravity(gravity)) return false;
    profile.gravityMps2 = static_cast<float>(gravity);
    return true;
  }
  if (strcmp(command, "FM") == 0 || strcmp(command, "Fm") == 0) {
    next.useMagnetometer = command[1] == 'M';
    return true;
  }
  if (strcmp(command, "FC") == 0 || strcmp(command, "Fc") == 0) {
    next.useCalibration = command[1] == 'C';
    return true;
  }
  if (command[1] == '\0' || command[2] == '\0') return false;
  float *destination;
  size_t count = 3;
  if (command[1] == 'm') {
    auto &mag = next.calibration.magCalibration;
    switch (command[2]) {
      case 'o': destination = mag.hardIron.array; break;
      case 's': destination = mag.sensitivity.array; break;
      case 'm': destination = mag.softIron.array; count = 9; break;
      case 'r': destination = mag.misalignment.array; count = 9; break;
      default: return false;
    }
  } else {
    if (command[1] != 'a' && command[1] != 'g') return false;
    auto &inertial = command[1] == 'a' ? next.calibration.accelCalibration : next.calibration.gyroCalibration;
    switch (command[2]) {
      case 'o': destination = inertial.offset.array; break;
      case 's': destination = inertial.sensitivity.array; break;
      default: return false;
    }
  }
  double values[9];
  if (!parseSettingsValues(command + 3, values, count)) return false;
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i]) || std::fabs(values[i]) > FLT_MAX) return false;
    destination[i] = static_cast<float>(values[i]);
  }
  return validFusionSettings(next);
}

bool doublingCode(double value, unsigned first, uint8_t lastCode, uint8_t &code) {
  for (uint8_t i = 0; i <= lastCode; ++i) {
    if (value == (first << i)) {
      code = i;
      return true;
    }
  }
  return false;
}

// Stage all fields for a command before validating the complete candidate profile.
bool editEngineeringSettings(const char *command, Settings &next) {
  double v[4];
  if (command[0] == 'R') {
    uint8_t rate;
    if (!parseSettingsValues(command + 1, v, 1) || !doublingCode(v[0], 25, 4, rate)) return false;
    next.imuOdr = BMI3_ACC_ODR_25HZ + rate;
    return true;
  }
  if (strncmp(command, "Mr", 2) == 0) {
    if (!parseSettingsValues(command + 2, v, 2) ||
        !doublingCode(v[1], 1, BMM350_AVERAGING_8, next.magAverage)) return false;
    for (uint8_t code = BMM350_DATA_RATE_400HZ; code <= BMM350_DATA_RATE_1_5625HZ; ++code) {
      next.magOdr = code;
      if (v[0] == 1000000.0 / magPeriodUs(next)) return true;
    }
    return false;
  }
  if (strncmp(command, "Ia", 2) != 0 && strncmp(command, "Ig", 2) != 0) return false;
  const bool accel = command[1] == 'a';
  uint8_t &range = accel ? next.accelRange : next.gyroRange;
  uint8_t &avg = accel ? next.accelAverage : next.gyroAverage;
  uint8_t &mode = accel ? next.accelMode : next.gyroMode;
  uint8_t &bw = accel ? next.accelBandwidth : next.gyroBandwidth;
  if (!parseSettingsValues(command + 2, v, 4) ||
      !doublingCode(v[0], accel ? 2 : 125, accel ? BMI3_ACC_RANGE_16G : BMI3_GYR_RANGE_2000DPS, range) ||
      !doublingCode(v[1], 1, BMI3_ACC_AVG64, avg) ||
      !doublingCode(v[3], 2, BMI3_ACC_BW_ODR_QUARTER, bw)) return false;
  if (v[2] != BMI3_ACC_MODE_LOW_PWR && v[2] != BMI3_ACC_MODE_NORMAL && v[2] != BMI3_ACC_MODE_HIGH_PERF) return false;
  mode = static_cast<uint8_t>(v[2]);
  return true;
}

LiveProfile liveProfile();
SetupFailure currentLocalFailure();
void restoreLiveProfile(const LiveProfile &previous, Print &output);

LiveProfile liveProfile() {
  LinkSettings radio = settings.links;
  radio.bleEnabled = bleOn;
  if (bleOn) {
    radio.bleMode = static_cast<uint8_t>(ble.getMode());
    radio.blePower = bleActivePower;
    memcpy(radio.bleName, bleActiveName, sizeof(radio.bleName));
  }
  return {settings, measurementRunning, dataReporting, gnss.requestedOn(), radio};
}

SetupFailure currentLocalFailure() {
  if (modeHasMotionSensors(settings.mode) && !acquisition.isReady())
    return {acquisition.failedOperation(), acquisition.failedStatus()};
  if (modeRunsFusion(settings.mode) && !fusionReady) return {"Fusion initialization", 0};
  return {acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus()};
}

void restoreLiveProfile(const LiveProfile &previous, Print &output) {
  lastRollbackFailure = {};
  settings = previous.settings;
  measurementRunning = previous.running;
  dataReporting = previous.reporting;
  logSetLevel(settings.links.logLevel);
  panel.setContrast(settings.oledContrast);
  gnss.requestRate(settings.gnssRateHz);
  acquisition.stop();
  acquisition.stopBarometer();
  if (!acquisition.setBusClock(Wire, i2cClockHz(settings)))
    lastRollbackFailure = {"restore I2C clock", 0};
  if (!applyLocalMeasurement(output, true) && !lastRollbackFailure.operation)
    lastRollbackFailure = currentLocalFailure();
  if (!setMeasurementGnss(previous.gnssOn, output) && !lastRollbackFailure.operation)
    lastRollbackFailure = {"restore GNSS power request", 0};
  if (lastRollbackFailure.operation)
    replyLine(output, LOG_LEVEL_ERROR, "Profile rollback failed at %s (status %d). Send i for status.",
              lastRollbackFailure.operation, lastRollbackFailure.status);
}

void rollbackPendingProfile() {
  const auto previous = *pendingProfileRollback;
  pendingProfileRollback.reset();
  lastRejectedChange = {bleLastFailure, 0};
  restoreLiveProfile(previous, firmwareDiagnostics);
  if (bleShutdownIncomplete) lastRollbackFailure = {"restore BLE radio after incomplete shutdown", 0};
}

void useDefaultMotionSampling(Settings &profile) {
  if (!acquisition.isImuReady()) {
    profile.imuOdr = kDefaultSettings.imuOdr;
    profile.accelRange = kDefaultSettings.accelRange;
    profile.gyroRange = kDefaultSettings.gyroRange;
    profile.accelAverage = kDefaultSettings.accelAverage;
    profile.gyroAverage = kDefaultSettings.gyroAverage;
    profile.accelMode = kDefaultSettings.accelMode;
    profile.gyroMode = kDefaultSettings.gyroMode;
    profile.accelBandwidth = kDefaultSettings.accelBandwidth;
    profile.gyroBandwidth = kDefaultSettings.gyroBandwidth;
  }
  if (!acquisition.isMagnetometerReady()) {
    profile.magOdr = kDefaultSettings.magOdr;
    profile.magAverage = kDefaultSettings.magAverage;
  }
}

bool applyProfile(const Settings &next, Print &output, CommandSource source, bool atBoot = false) {
  const auto previous = liveProfile();
  const bool start = next.mode != MeasurementMode::Off &&
                     (atBoot ? next.autostart != 0 : previous.running || previous.gnssOn);
  const bool wantGnss = start && next.gnssEnabled;
  const bool transition = profileNeedsBleTransition(next.links);
  if (!atBoot && (bleChange != BleChange::Idle || (next.links.bleEnabled && bleShutdownIncomplete))) {
    replyLine(output, LOG_LEVEL_ERROR, "BLE is busy or requires a reboot. Send i for status.");
    return false;
  }

  if (!acquisition.setBusClock(Wire, i2cClockHz(next))) {
    lastRejectedChange = {"I2C clock change", 0};
    replyLine(output, LOG_LEVEL_ERROR, "Profile I2C clock change failed. Send i for status.");
    if (!atBoot) {
      if (!acquisition.isBusClockConfirmed()) lastRollbackFailure = {"restore I2C clock", 0};
      return false;
    }
    bootReport.rejectedProfile = lastRejectedChange;
  }
  settings = next;
  if (atBoot && bootReport.rejectedProfile.operation) {
    settings.fastI2c = kDefaultSettings.fastI2c;
    if (!acquisition.setBusClock(Wire, i2cClockHz(settings))) lastRollbackFailure = {"default I2C clock", 0};
  }
  measurementRunning = start && (modeHasMotionSensors(settings.mode) || settings.mode == MeasurementMode::Gnss);
  acquisition.stop();
  const bool barometerWasReady = acquisition.isBarometerReady();
  acquisition.stopBarometer();
  if (!atBoot && barometerWasReady && acquisition.failedBarometerOperation()) {
    lastRejectedChange = {acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus()};
    replyLine(output, LOG_LEVEL_ERROR, "Could not stop BMP581 for profile change (status %d).",
              lastRejectedChange.status);
    restoreLiveProfile(previous, output);
    return false;
  }
  const bool localReady = applyLocalMeasurement(output, true);
  if (atBoot && !localReady) {
    if (modeHasMotionSensors(settings.mode) && (!acquisition.isReady() ||
        (modeRunsFusion(settings.mode) && !fusionReady))) {
      const bool motionReady = acquisition.isReady();
      bootReport.rejectedProfile = motionReady ? SetupFailure{"Fusion initialization", 0} :
                                                  SetupFailure{acquisition.failedOperation(), acquisition.failedStatus()};
      if (!motionReady) useDefaultMotionSampling(settings);
      else {
        settings.fusion = kDefaultSettings.fusion;
        settings.gravityMps2 = kDefaultSettings.gravityMps2;
      }
      const bool usedImuDefaults = !acquisition.isImuReady();
      const bool usedMagDefaults = !acquisition.isMagnetometerReady();
      startMotion(settings, output);
      bootReport.motionDefaultsApplied = (usedImuDefaults && acquisition.isImuReady()) ||
                                         (usedMagDefaults && acquisition.isMagnetometerReady()) ||
                                         (motionReady && fusionReady);
    }
    if (modeHasBarometer(settings.mode) && !acquisition.isBarometerReady()) {
      bootReport.savedBarometerFailure = {acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus()};
      settings.barometerPreset = kDefaultSettings.barometerPreset;
      bootReport.barometerDefaultsApplied = startBarometer(settings.barometerPreset, output);
    }
  }

  if (!atBoot && !localReady) {
    lastRejectedChange = currentLocalFailure();
    restoreLiveProfile(previous, output);
    return false;
  }
  gnss.requestRate(settings.gnssRateHz);
  const bool gnssApplied = setMeasurementGnss(wantGnss, output);
  if (!atBoot && !gnssApplied) {
    lastRejectedChange = {"GNSS power request", 0};
    restoreLiveProfile(previous, output);
    return false;
  }
  if (settings.mode == MeasurementMode::Gnss) measurementRunning = gnss.requestedOn();
  if (!transition && bleOn && settings.links.blePower != bleActivePower &&
      !applyBlePower(settings.links.blePower)) {
    lastRejectedChange = {"BLE transmit power change", 0};
    restoreLiveProfile(previous, output);
    if (previous.radio.blePower != kBlePowerAuto && !applyBlePower(previous.radio.blePower))
      lastRollbackFailure = {"restore BLE transmit power", 0};
    return false;
  }
  panel.setContrast(settings.oledContrast);
  if (settings.links.dataLinks == 0) dataReporting = false;
  if (transition) {
    if (!atBoot) pendingProfileRollback = previous;
    scheduleBleChange(source);
  }
  return gnssApplied;
}

void handlePersistenceCommand(const char *command, Print &output, CommandSource source) {
  if (strcmp(command, "Ps") == 0) {
    if (saveSettings(settings)) replyLine(output, LOG_LEVEL_INFO, "Settings saved.");
    else replyLine(output, LOG_LEVEL_ERROR, "Saving settings failed.");
  } else if (strcmp(command, "Pc") == 0) {
    if (clearSettings()) replyLine(output, LOG_LEVEL_INFO, "Saved settings cleared.");
    else replyLine(output, LOG_LEVEL_ERROR, "Clearing saved settings failed.");
  } else if (strcmp(command, "Pr") == 0) {
    if (applyProfile(kDefaultSettings, output, source)) {
      replyLine(output, LOG_LEVEL_INFO, pendingProfileRollback
                ? "Default settings applied locally. BLE transition pending. Send i for status."
                : "Default settings applied. Send s to review.");
      logSetLevel(settings.links.logLevel);
    }
  } else if (strcmp(command, "Pd") == 0 || strcmp(command, "Pl") == 0) {
    Settings saved;
    const SettingsRead status = readSettings(saved);
    if (status == SettingsRead::Missing) {
      replyLine(output, command[1] == 'd' ? kReplyText : LOG_LEVEL_ERROR, "No saved settings.");
    } else if (status == SettingsRead::Invalid) {
      replyLine(output, command[1] == 'd' ? kReplyText : LOG_LEVEL_ERROR, "Saved settings are invalid or from an unsupported version.");
    } else if (command[1] == 'd') {
      output.println("[#] Saved settings.");
      printSettings(saved, output);
    } else {
      if (applyProfile(saved, output, source)) {
        replyLine(output, LOG_LEVEL_INFO, pendingProfileRollback
                  ? "Saved settings applied locally. BLE transition pending. Send i for status."
                  : "Saved settings loaded. Send s to review.");
        logSetLevel(settings.links.logLevel);
      }
    }
  } else {
    replyLine(output, LOG_LEVEL_ERROR, "Use Ps, Pl, Pd, Pc or Pr.");
  }
}

void printBarometer(Print &output, int level) {
  replyLine(output, level, "BMP581 %s. Sea-level reference %.2f mbar.",
                zeroPressureMbar > 0 ? "zeroed" : "absolute", seaLevelPressureMbar);
  const auto *sample = acquisition.recentBarometer();
  if (!sample) {
    replyLine(output, level, "No fresh BMP581 sample.");
    return;
  }
  const auto value = barometerReadout(sample->pressurePa);
  replyLine(output, level, "Pressure %.3f mbar (absolute %.3f mbar), altitude %.2f m, temperature %.2f C",
                value.pressureMbar, value.absoluteMbar, value.altitudeM, sample->temperatureC);
}

void handleBarometerProfileCommand(const char *selection, Print &output) {
  if (*selection != '\0') {
    if (*selection < '0' || *selection > '2' || selection[1] != '\0') {
      replyLine(output, LOG_LEVEL_ERROR, "Use Qm0 (Balanced), Qm1 (Quiet) or Qm2 (Fast).");
      return;
    }
    const auto requested = static_cast<BarometerPreset>(*selection - '0');
    if (measurementRunning && modeHasBarometer(settings.mode) &&
        (requested != settings.barometerPreset || !acquisition.isBarometerReady())) {
      acquisition.stopBarometer();
      if (!startBarometer(requested, output)) {
        lastRejectedChange = {acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus()};
        if (!startBarometer(settings.barometerPreset, output)) {
          lastRollbackFailure = {acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus()};
        } else {
          replyLine(output, LOG_LEVEL_INFO, "Previous BMP581 profile restored.");
        }
        return;
      }
    }
    settings.barometerPreset = requested;
    replyLine(output, LOG_LEVEL_INFO, "BMP581 %s selected. Send Qm to review or Ps to save.",
              barometerProfile(requested).name);
    return;
  }
  printBarometerProfile(settings.barometerPreset, output);
}

void handleBarometerCommand(const char *command, Print &output) {
  if (strncmp(command, "Qm", 2) == 0) {
    handleBarometerProfileCommand(command + 2, output);
    return;
  }
  if (strcmp(command, "QZ") == 0) {
    const auto *sample = acquisition.recentBarometer();
    if (!sample) {
      replyLine(output, LOG_LEVEL_ERROR, "Cannot zero BMP581 without a fresh pressure sample.");
      return;
    }
    zeroPressureMbar = sample->pressurePa / 100.0;
  } else if (strcmp(command, "Qz") == 0) {
    zeroPressureMbar = 0;
  } else if (strncmp(command, "Qp", 2) == 0) {
    double pressure;
    if (!parseSettingsValues(command + 2, &pressure, 1) ||
        !(pressure >= FLT_MIN && pressure <= FLT_MAX)) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Qp<mbar> with a positive sea-level pressure, e.g. Qp1013.25.");
      return;
    }
    seaLevelPressureMbar = pressure;
  } else if (strcmp(command, "Q") != 0) {
    replyLine(output, LOG_LEVEL_ERROR, "Use Q, Qm, Qz, QZ or Qp<mbar>.");
    return;
  }
  const int level = strcmp(command, "Q") == 0 ? kReplyText : LOG_LEVEL_INFO;
  if (level == kReplyText || logGetLevel() <= level) printBarometer(output, level);
}

// Distinguish receiver communication from acquisition, and never present a
// stale or invalid position as the current fix.
void printGnssStatus(Print &output, bool details) {
  using State = GnssReceiver::State;
  const auto status = gnss.status();
  const uint32_t now = millis();
  const uint32_t age = now - status.receivedMs;
  const bool fresh = status.havePvt && age < GnssReceiver::kPvtTimeoutMs;
  const bool fix = fresh && GnssReceiver::validPosition(status.pvt);
  const char *message = "";
  if (!gnss.requestedOn()) {
    message = status.state == State::Off ? "off" : "power-off requested";
  } else {
    switch (status.state) {
      case State::Off: message = "power-on requested"; break;
      case State::Settling: message = "power settling"; break;
      case State::Probing: message = "probing UART"; break;
      case State::NoResponse: message = "no receiver response, retrying"; break;
      case State::Configuring: message = "configuring receiver"; break;
      case State::ConfigError: message = "configuration failed, retrying"; break;
      case State::Receiving:
        if (fresh) {
          message = fix ? "valid fix" : "acquiring, no valid fix";
        } else if (status.havePvt || now - status.stateSinceMs >= GnssReceiver::kPvtTimeoutMs) {
          message = "NAV-PVT timed out";
        } else {
          message = "waiting for NAV-PVT";
        }
        break;
    }
  }
  output.printf("[#] GNSS %s, %lu USB records dropped\n", message,
                static_cast<unsigned long>(usbGnssDropped));
  output.printf("[#] GNSS receiver failures since boot %lu, last operation: %s\n",
                static_cast<unsigned long>(status.failures), status.lastErrorOperation ? status.lastErrorOperation : "none");
  if (!details) return;
  output.printf("[#] GNSS power %s (requested %s)\n", status.state == State::Off ? "off" : "on",
                gnss.requestedOn() ? "on" : "off");
  if (status.versionKnown) {
    output.printf("[#] Receiver firmware %u.%02u\n", static_cast<unsigned>(status.firmwareMajor),
                  static_cast<unsigned>(status.firmwareMinor));
  }
  if (status.havePvt) {
    output.printf("[#] NAV-PVT age %lu ms\n", static_cast<unsigned long>(age));
  } else {
    output.println("[#] NAV-PVT age unavailable");
  }
  output.printf("[#] NAV-PVT rate requested %u Hz", static_cast<unsigned>(settings.gnssRateHz));
  if (status.configuredRateHz > 0) {
    output.printf(", configured %u Hz", static_cast<unsigned>(status.configuredRateHz));
  }
  if (fresh && status.sampleIntervalUs > 0) {
    output.printf(", observed %.2f samples/s\n", 1.0e6 / status.sampleIntervalUs);
  } else {
    output.println(", observed rate unavailable");
  }
  if (fresh) {
    output.printf("[#] Fix type %u, %u satellites used\n", static_cast<unsigned>(status.pvt.fixType),
                  static_cast<unsigned>(status.pvt.numSV));
  }
}

void handleGnssCommand(const char *command, Print &output) {
  if (strcmp(command, "G") == 0) {
    const auto status = gnss.status();
    if (!gnss.requestedOn() || !status.havePvt || millis() - status.receivedMs >= GnssReceiver::kPvtTimeoutMs) {
      replyLine(output, kReplyText, "No fresh GNSS record. Send Gs for status.");
      return;
    }
    char row[kGnssRowBytes];
    const int length = formatGnssRecord(status, row, sizeof(row));
    if (length > 0 && static_cast<size_t>(length) < sizeof(row)) {
      // The logger supplies the reply prefix and line ending.
      row[length - 1] = '\0';
      replyLine(output, kReplyText, "%s", row + (sizeof(kGnssStreamPrefix) - 1));
    }
  } else if (strcmp(command, "Gs") == 0) {
    printGnssStatus(output, true);
  } else if (strncmp(command, "Gr", 2) == 0) {
    double value;
    if (!parseSettingsValues(command + 2, &value, 1) || !(value >= 1 && value <= GnssReceiver::kMaxRateHz) ||
        std::floor(value) != value) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Gr1, Gr2, or Gr3 for NAV-PVT updates per second.");
      return;
    }
    settings.gnssRateHz = static_cast<uint8_t>(value);
    gnss.requestRate(settings.gnssRateHz);
    replyLine(output, LOG_LEVEL_INFO, "GNSS requested %u Hz. Send Gs for status or Ps to save.",
                  static_cast<unsigned>(settings.gnssRateHz));
  } else if (strcmp(command, "G1") == 0) {
    if (GnssBoard::kReceiver != GnssBoard::Receiver::MaxM10s) {
      replyLine(output, LOG_LEVEL_ERROR, "MAX-M10S is not selected in the board profile.");
    } else {
      if (setMeasurementGnss(true, output)) {
        settings.gnssEnabled = 1;
        if (settings.mode == MeasurementMode::Gnss) measurementRunning = true;
        replyLine(output, LOG_LEVEL_INFO, "GNSS power-on requested. Save with Ps.");
      }
    }
  } else if (strcmp(command, "G0") == 0) {
    if (setMeasurementGnss(false, output)) {
      settings.gnssEnabled = 0;
      if (settings.mode == MeasurementMode::Gnss) measurementRunning = false;
      replyLine(output, LOG_LEVEL_INFO, "GNSS power-off requested. Save with Ps.");
    }
  } else {
    replyLine(output, LOG_LEVEL_ERROR, "Use G for CSV, Gs for status, G1/G0 for power or Gr<Hz> for update rate.");
  }
}

void printMeasurementState(Print &output) {
  const bool localReady = localMeasurementReady(settings.mode);
  const char *state = !measurementRunning ? "stopped" : localReady ? "running" : "requested, sensors unavailable";
  output.printf("[#] Measurement m%u %s, %s, autostart %s, GNSS %s.\n",
                static_cast<unsigned>(settings.mode), measurementModeName(settings.mode),
                state, settings.autostart ? "on" : "off",
                gnss.requestedOn() ? "requested on" : "requested off");
}

void handleMeasurementCommand(const char *command, Print &output) {
  MeasurementMode mode = settings.mode;
  const char action = command[0];
  if (action == 'A') {
    if (command[1] == '\0') {
      printMeasurementState(output);
      return;
    }
    double value;
    if (!parseSettingsValues(command + 1, &value, 1) || (value != 0 && value != 1)) {
      replyLine(output, LOG_LEVEL_ERROR, "Use A0 or A1 for measurement autostart off or on.");
      return;
    }
    settings.autostart = value == 1;
    replyLine(output, LOG_LEVEL_INFO, "Autostart %s. Save with Ps.", settings.autostart ? "on" : "off");
    return;
  }

  const bool selecting = action == 'm';
  if (selecting) {
    if (command[1] == '\0') {
      printMeasurementState(output);
      return;
    }
    double value;
    if (!parseSettingsValues(command + 1, &value, 1) || value < 0 ||
        value > static_cast<uint8_t>(MeasurementMode::FusionAll) || std::floor(value) != value) {
      replyLine(output, LOG_LEVEL_ERROR, "Use m0 off, m1-m4 Body Sensors/GNSS, or m5-m7 Fusion. Send ? for modes.");
      return;
    }
    mode = static_cast<MeasurementMode>(static_cast<uint8_t>(value));
  }

  const bool active = measurementRunning || gnss.requestedOn();
  const bool start = selecting ? mode != MeasurementMode::Off : action == '>' || (action == '.' && !active);
  const bool gnssEnabled = selecting ? modeHasGnss(mode) : settings.gnssEnabled != 0;
  const bool wantGnss = start && mode != MeasurementMode::Off && gnssEnabled;
  if (start && !modeHasMotionSensors(mode) && !wantGnss) {
    replyLine(output, LOG_LEVEL_ERROR, "Nothing to start. Select a measurement mode first.");
    return;
  }
  if (!selecting && !start && !active) {
    replyLine(output, LOG_LEVEL_INFO, "Already stopped.");
    return;
  }

  if (!selecting && start && active && gnss.requestedOn() == wantGnss &&
      localMeasurementReady(mode)) {
    replyLine(output, LOG_LEVEL_INFO, "Already running.");
    return;
  }
  const auto previous = liveProfile();
  settings.mode = mode;
  settings.gnssEnabled = gnssEnabled;
  measurementRunning = start && (modeHasMotionSensors(mode) || mode == MeasurementMode::Gnss);
  const bool localReady = applyLocalMeasurement(output, true);
  if (!localReady || !setMeasurementGnss(wantGnss, output)) {
    lastRejectedChange = localReady ? SetupFailure{"GNSS power request", 0} : currentLocalFailure();
    restoreLiveProfile(previous, output);
    return;
  }
  replyLine(output, LOG_LEVEL_INFO, start ? "Started %s." : "Stopped %s.", measurementModeName(settings.mode));
}

// Render the stored boot state even after a command changes the live profile.
void printBootReport(Print &output) {
  const char *gnssState = bootReport.gnssRequested ? "start requested" :
                          bootReport.profile.mode != MeasurementMode::Off &&
                          bootReport.profile.autostart && bootReport.profile.gnssEnabled ? "start failed" : "off";
  output.printf("[#] Boot %s, settings %s, GNSS %s, BLE %s\n",
                bootReport.wokeFromButton ? "D12 wake" : "startup", bootReport.profileSource, gnssState,
                bootReport.bleReady ? "started" : bootReport.profile.links.bleEnabled ? "failed to start" : "off");
  output.printf("[#] Boot measurement m%u %s, %s, autostart %s\n",
                static_cast<unsigned>(bootReport.profile.mode), measurementModeName(bootReport.profile.mode),
                bootReport.measurementRunning ? "running" : "stopped", bootReport.profile.autostart ? "on" : "off");
  output.printf("[#] Boot host serial setting %lu baud, I2C %lu kHz\n",
                static_cast<unsigned long>(bootReport.profile.hostSerialBaud),
                static_cast<unsigned long>(i2cClockHz(bootReport.profile) / 1000));
  if (bootReport.rejectedProfile.operation) {
    output.printf("[#] Boot saved profile failed at %s (status %d)\n",
                  bootReport.rejectedProfile.operation, bootReport.rejectedProfile.status);
    if (bootReport.motionDefaultsApplied) output.println("[#] Boot motion or Fusion defaults applied.");
  }
  if (bootReport.savedBarometerFailure.operation) {
    replyLine(output, kReplyText, "Boot saved BMP581 setup failed at %s (status %d); default preset %s",
              bootReport.savedBarometerFailure.operation, bootReport.savedBarometerFailure.status,
              bootReport.barometerDefaultsApplied ? "applied" : "failed");
  }
  const bool motionSensorsExpected = bootReport.measurementRunning && modeHasMotionSensors(bootReport.profile.mode);
  const bool barometerExpected = bootReport.measurementRunning && modeHasBarometer(bootReport.profile.mode);
  output.printf("[#] Boot BMI323 0x%02X and BMM350 0x%02X %s\n",
                static_cast<unsigned>(Board::Bmi323::kAddress), static_cast<unsigned>(Board::Bmm350::kAddress),
                !motionSensorsExpected ? "idle" : bootReport.motionSetup.operation ? "setup failed" : "ready");
  if (motionSensorsExpected && bootReport.motionSetup.operation) {
    output.printf("[#] Boot sensor setup failed at %s (status %d)\n",
                  bootReport.motionSetup.operation, bootReport.motionSetup.status);
  } else if (motionSensorsExpected) {
    const auto &profile = bootReport.profile;
    output.printf("[#] Boot BMI323 %lu Hz, accel %ug avg %u mode %u, gyro %u dps avg %u mode %u\n",
                  static_cast<unsigned long>(imuRateHz(profile)), 2U << profile.accelRange,
                  1U << profile.accelAverage, static_cast<unsigned>(profile.accelMode),
                  static_cast<unsigned>(kGyroRanges[profile.gyroRange]), 1U << profile.gyroAverage,
                  static_cast<unsigned>(profile.gyroMode));
    output.printf("[#] Boot BMM350 %.6g Hz, average %u\n", 1000000.0 / magPeriodUs(profile), 1U << profile.magAverage);
  }
  if (!barometerExpected) {
    output.printf("[#] Boot BMP581 0x%02X idle\n", static_cast<unsigned>(Board::Bmp581::kAddress));
  } else if (bootReport.barometerSetup.operation) {
    output.printf("[#] Boot BMP581 0x%02X failed at %s (status %d)\n",
                  static_cast<unsigned>(Board::Bmp581::kAddress), bootReport.barometerSetup.operation,
                  bootReport.barometerSetup.status);
  } else {
    const auto &profile = barometerProfile(bootReport.profile.barometerPreset);
    output.printf("[#] Boot BMP581 0x%02X ready at %u Hz (%s)\n", static_cast<unsigned>(Board::Bmp581::kAddress),
                  static_cast<unsigned>(profile.sampling.rateHz), profile.name);
  }
  const bool fusionExpected = bootReport.measurementRunning && modeRunsFusion(bootReport.profile.mode);
  output.printf("[#] Boot Fusion %s\n", !fusionExpected ? "idle" : bootReport.fusionReady ? "ready" :
                bootReport.motionSetup.operation ? "waiting for sensor setup" : "failed to start");
}

// Print current counters and retain the last driver error after recovery.
void printSensorStatus(Print &output, const char *name, const SensorHealth &health, SensorCounts counts,
                       double requestedHz, const char *operation, int8_t lastError);
void printSensorStatus(Print &output, const char *name, const SensorHealth &health, SensorCounts counts,
                       double requestedHz, const char *operation, int8_t lastError) {
  output.printf("[#] %s %.6g Hz requested", name, requestedHz);
  if (health.rateMeasured) output.printf(", %.2f Hz observed across %lu ms",
                                         static_cast<double>(health.observedHz), static_cast<unsigned long>(health.rateWindowMs));
  if (health.haveSample) output.printf(", last accepted read %lu ms ago",
                                       static_cast<unsigned long>(millis() - health.lastSampleMs));
  else output.print(", no valid sample yet");
  if (health.fault) output.printf(", %s", health.fault);
  output.printf("\n[#] %s %lu edges, %lu samples, %lu missed, %lu read errors", name,
                static_cast<unsigned long>(counts.edges), static_cast<unsigned long>(counts.samples),
                static_cast<unsigned long>(counts.missed), static_cast<unsigned long>(counts.errors));
  if (counts.errors) output.printf(", last error at %s (status %d)\n", operation, lastError);
  else output.print(", last error none\n");
}

bool useShortPanelTimeout() {
  return panelTimeoutOverrideMs == 1;
}

bool acquisitionWaitEligible() {
  const MeasurementMode mode = settings.mode;
  const bool supportedMode = mode == MeasurementMode::BodySensors || mode == MeasurementMode::BodyBarometer ||
                             mode == MeasurementMode::Fusion || mode == MeasurementMode::FusionBarometer;
  return measurementRunning && acquisition.isReady() && (!modeRunsFusion(mode) || fusionReady) && !gnss.requestedOn() &&
         supportedMode && (!modeHasBarometer(mode) || acquisition.isBarometerReady()) &&
         !settings.fastI2c && acquisition.isBusClockConfirmed() &&
         settings.imuOdr == Board::Bmi323::kOdrSetting && settings.magOdr == Board::Bmm350::kOdrSetting;
}

bool acquisitionWaitRequested() {
  if (acquisitionWait != AcquisitionWait::ModeDefault) return acquisitionWait == AcquisitionWait::On;
  return !calibrationCapture.recording() &&
         (settings.mode == MeasurementMode::BodySensors ||
          (settings.mode == MeasurementMode::BodyBarometer && settings.barometerPreset == BarometerPreset::Balanced));
}

const char *acquisitionWaitState() {
  if (!acquisitionWaitRequested()) return "off";
  return acquisitionWaitEligible() ? "enabled" : "armed, profile inactive";
}

constexpr int64_t kResourceSampleUs = 500000;
constexpr int64_t kResourceHistoryUs = 10000000;
constexpr size_t kResourceSampleCount = kResourceHistoryUs / kResourceSampleUs;
constexpr uint32_t kResourceHeapCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

#if !CONFIG_FREERTOS_SMP && configGENERATE_RUN_TIME_STATS && INCLUDE_xTaskGetIdleTaskHandle && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER
#define ACTIVITY_CPU_RUNTIME_STATS 1
#endif

struct ResourceSample {
  int64_t endUs;
  int64_t intervalUs;
  uint32_t loopPasses;
  size_t freeHeap;
  size_t largestBlock;
#ifdef ACTIVITY_CPU_RUNTIME_STATS
  float cpuBusy[configNUMBER_OF_CORES];
#endif
};

ResourceSample resourceHistory[kResourceSampleCount]{};
size_t nextResourceSample = 0;
int64_t resourceIntervalStartUs = 0;
uint32_t resourceLoopPasses = 0;

void sampleSystemResources() {
  ++resourceLoopPasses;
  const int64_t nowUs = esp_timer_get_time();
  const int64_t elapsedUs = nowUs - resourceIntervalStartUs;
  if (resourceIntervalStartUs && elapsedUs < kResourceSampleUs) return;

  ResourceSample sample{};
#ifdef ACTIVITY_CPU_RUNTIME_STATS
  static configRUN_TIME_COUNTER_TYPE previousIdleUs[configNUMBER_OF_CORES]{};
  for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
    const auto idleUs = ulTaskGetIdleRunTimeCounterForCore(core);
    const auto idleDeltaUs = idleUs - previousIdleUs[core];
    previousIdleUs[core] = idleUs;
    // Counters are updated on context switches and can straddle sample boundaries.
    sample.cpuBusy[core] = 100.0f * (1.0f - std::min(1.0f, static_cast<float>(idleDeltaUs) / elapsedUs));
  }
#endif
  if (resourceIntervalStartUs && elapsedUs <= kResourceHistoryUs) {
    sample.endUs = nowUs;
    sample.intervalUs = elapsedUs;
    sample.loopPasses = resourceLoopPasses;
    sample.freeHeap = heap_caps_get_free_size(kResourceHeapCaps);
    sample.largestBlock = heap_caps_get_largest_free_block(kResourceHeapCaps);
    resourceHistory[nextResourceSample] = sample;
    nextResourceSample = (nextResourceSample + 1) % kResourceSampleCount;
  }
  resourceIntervalStartUs = nowUs;
  resourceLoopPasses = 0;
}

void printResourceInfo(Print &output) {
  output.printf("[#] Internal heap minimum since boot %zu bytes, largest free block now %zu bytes\n",
                heap_caps_get_minimum_free_size(kResourceHeapCaps), heap_caps_get_largest_free_block(kResourceHeapCaps));
  const int64_t windowStartUs = esp_timer_get_time() - kResourceHistoryUs;
  const auto &latest = resourceHistory[(nextResourceSample + kResourceSampleCount - 1) % kResourceSampleCount];
  if (!latest.endUs || latest.endUs <= windowStartUs) {
    output.println("[#] Resource history waiting for a sample");
    return;
  }

  size_t count = 0;
  auto minimum = latest;
  auto maximum = latest;
  float minLoopHz = static_cast<float>(latest.loopPasses) * 1000000 / latest.intervalUs;
  float maxLoopHz = minLoopHz;
  int64_t totalUs = 0;
  uint64_t totalPasses = 0;
  for (const auto &sample : resourceHistory) {
    if (!sample.endUs || sample.endUs <= windowStartUs) continue;
    ++count;
    minimum.freeHeap = std::min(minimum.freeHeap, sample.freeHeap);
    maximum.freeHeap = std::max(maximum.freeHeap, sample.freeHeap);
    minimum.largestBlock = std::min(minimum.largestBlock, sample.largestBlock);
    maximum.largestBlock = std::max(maximum.largestBlock, sample.largestBlock);
    const float loopHz = static_cast<float>(sample.loopPasses) * 1000000 / sample.intervalUs;
    minLoopHz = std::min(minLoopHz, loopHz);
    maxLoopHz = std::max(maxLoopHz, loopHz);
    totalUs += sample.intervalUs;
    totalPasses += sample.loopPasses;
#ifdef ACTIVITY_CPU_RUNTIME_STATS
    for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
      minimum.cpuBusy[core] = std::min(minimum.cpuBusy[core], sample.cpuBusy[core]);
      maximum.cpuBusy[core] = std::max(maximum.cpuBusy[core], sample.cpuBusy[core]);
    }
#endif
  }
  output.printf("[#] Resource history last 10 s (%zu samples), free heap %zu..%zu bytes, largest block %zu..%zu bytes\n",
                count, minimum.freeHeap, maximum.freeHeap, minimum.largestBlock, maximum.largestBlock);
  output.printf("[#] Main loop %.0f passes/s average (%.0f..%.0f)\n",
                static_cast<double>(totalPasses) * 1000000 / totalUs, minLoopHz, maxLoopHz);
#ifdef ACTIVITY_CPU_RUNTIME_STATS
  for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
    output.printf("[#] CPU core %d busy %.1f%% latest (%.1f..%.1f%%)\n", static_cast<int>(core),
                  latest.cpuBusy[core], minimum.cpuBusy[core], maximum.cpuBusy[core]);
  }
#else
  output.println("[#] CPU load unavailable with this FreeRTOS build");
#endif
}

void printI2cProbe(Print &output, const I2cProbe &probe) {
  output.printf("%lu Hz, SDA=%u SCL=%u", static_cast<unsigned long>(probe.clockHz), probe.sda, probe.scl);
  if (probe.clockHz) {
    output.print(", Wire status");
    for (size_t i = 0; i < sizeof(kI2cProbeAddresses); ++i) {
      output.printf(" 0x%02X=%u", kI2cProbeAddresses[i], probe.status[i]);
    }
  }
  output.println();
}

void printUsbTransportStatus(Print &output) {
  output.printf("[#] USB telemetry %s, %zu/%zu firmware bytes queued, %lu sensor rows and %lu GNSS records dropped\n",
                usbDataEnabled() ? "on" : "off", usbOutput.available(), usbOutput.capacity(),
                static_cast<unsigned long>(usbRowsDropped), static_cast<unsigned long>(usbGnssDropped));
  output.printf("[#] USB bus %s, host %s, %lu detach queue resets, %lu replies dropped\n",
                usbBusPresent ? "present" : "absent", usbHostReady ? "ready" : "not ready",
                static_cast<unsigned long>(usbQueueResets), static_cast<unsigned long>(usbReplyDrops));
  output.printf("[#] Telemetry formatting failures before enqueue (both links): %lu\n",
                static_cast<unsigned long>(telemetryFormatErrors));
  output.printf("[#] USB diagnostic lines dropped, firmware %lu, BLE library %lu\n",
                static_cast<unsigned long>(firmwareDiagnostics.droppedLines()),
                static_cast<unsigned long>(bleDiagnostics.droppedLines()));
}

void printBleTransportStatus(Print &output) {
  const char *state = bleShutdownIncomplete ? "shutdown incomplete" : !bleOn ? "off" :
                       bleChange == BleChange::DrainReply ? "draining reply" :
                       blePeerClosing ? "waiting for peer disconnect" : bleSubscribed ? "subscribed" :
                       ble.isConnected() ? "connected, awaiting subscription" : "advertising";
  output.printf("[#] BLE %s, telemetry %s, %zu/%zu firmware bytes queued, %lu sensor rows and %lu GNSS records dropped, %lu stall disconnects\n",
                state, bleDataEnabled() ? "on" : "off", bleOutput.available(), bleOutput.capacity(),
                static_cast<unsigned long>(bleRowsDropped), static_cast<unsigned long>(bleGnssDropped),
                static_cast<unsigned long>(bleStallDisconnects));
  if (bleLastFailure) output.printf("[#] BLE last transition failure: %s\n", bleLastFailure);
  if (bleOn) replyLine(output, kReplyText, "BLESerial notification bytes submitted: %lu",
                       static_cast<unsigned long>(ble.getBytesTx()));
  output.printf("[#] BLE replies dropped %lu, telemetry formatting failures before enqueue (both links) %lu\n",
                static_cast<unsigned long>(bleReplyDrops), static_cast<unsigned long>(telemetryFormatErrors));
}

// Report the retained boot result and the live state of each subsystem.
void printSystemInfo(Print &output) {
  output.printf("[#] MediBrick Activity v2 firmware %s\n", kFirmwareVersion);
  output.printf("[#] Host %s, uptime %lu s, free heap %zu bytes\n",
                ESP.getChipModel(), millis() / 1000UL, heap_caps_get_free_size(kResourceHeapCaps));
  printResourceInfo(output);
  output.printf("[#] I2C SDA D%u, SCL D%u, %lu Hz selected%s\n",
                static_cast<unsigned>(Board::I2c::kSda),
                static_cast<unsigned>(Board::I2c::kScl),
                static_cast<unsigned long>(i2cClockHz(settings)),
                acquisition.isBusClockConfirmed() ? "" : " (controller state unconfirmed)");
  const auto &probe = lastI2cFailureProbe;
  if (probe.operation) {
    output.printf("[#] I2C probe after %s failure: ", probe.operation);
    printI2cProbe(output, probe);
  }
  replyLine(output, kReplyText, "Host serial setting for next boot Ls%lu baud (native USB CDC ignores it)",
                static_cast<unsigned long>(settings.hostSerialBaud));
  printBootReport(output);
  printMeasurementState(output);
  printUsbTransportStatus(output);
  printBleTransportStatus(output);
  if (lastRejectedChange.operation)
    replyLine(output, kReplyText, "Last rejected change: %s (status %d)", lastRejectedChange.operation, lastRejectedChange.status);
  if (lastRollbackFailure.operation)
    replyLine(output, kReplyText, "Last rollback failure: %s (status %d)", lastRollbackFailure.operation, lastRollbackFailure.status);
  if (lastI2cRecovery.attempts) {
    const auto &recovery = lastI2cRecovery;
    replyLine(output, kReplyText, "I2C recovery %lu: %s, %lu Hz",
              static_cast<unsigned long>(recovery.attempts), recovery.reopened ? "controller reopened" : "controller failed",
              static_cast<unsigned long>(recovery.clockHz));
    if (recovery.reopened) {
      replyLine(output, kReplyText, "After I2C restart: BMI323/BMM350 %s, BMP581 %s. See live OLED/gauge state below.",
                !recovery.motionRequested ? "idle" : recovery.motionReady ? "ready" : "setup failed",
                !recovery.barometerRequested ? "idle" : recovery.barometerReady ? "ready" : "setup failed");
      if (recovery.motionFailure.operation)
        replyLine(output, kReplyText, "Recovery failed at %s (status %d)", recovery.motionFailure.operation, recovery.motionFailure.status);
      if (recovery.barometerFailure.operation)
        replyLine(output, kReplyText, "BMP581 recovery failed at %s (status %d)", recovery.barometerFailure.operation, recovery.barometerFailure.status);
    }
  }
  printGnssStatus(output, false);
  const auto &stats = acquisition.stats();
  if (!measurementRunning || !modeHasBarometer(settings.mode)) output.println("[#] BMP581 idle");
  if (const char *operation = acquisition.failedBarometerOperation()) {
    output.printf("[#] BMP581 setup failed at %s (status %d)\n", operation, acquisition.barometerSetupStatus());
  }
  const bool motionSensorsExpected = measurementRunning && modeHasMotionSensors(settings.mode);
  if (!motionSensorsExpected) {
    output.println("[#] BMI323/BMM350 idle");
  } else {
    replyLine(output, kReplyText, "BMI323 %s, BMM350 %s",
              acquisition.isImuReady() ? "ready" : "unavailable",
              acquisition.isMagnetometerReady() ? "ready" : "unavailable");
  }
  for (const auto &error : {acquisition.lastImuSetupError(), acquisition.lastMagnetometerSetupError()}) {
    if (error.operation) replyLine(output, kReplyText, "Last setup error at %s (status %d)", error.operation, error.status);
  }
  printSensorStatus(output, "BMI323", imuHealth, imuCounts(stats), imuRateHz(settings),
                    "readSample", stats.lastImuError);
  printSensorStatus(output, "BMM350", magHealth, magCounts(stats), 1000000.0 / magPeriodUs(settings),
                    "readSample", stats.lastMagError);
  printBarometerProfile(settings.barometerPreset, output);
  printSensorStatus(output, "BMP581", baroHealth, baroCounts(stats),
                    barometerProfile(settings.barometerPreset).sampling.rateHz,
                    stats.lastBaroErrorOperation, stats.lastBaroError);
  output.printf("[#] Maximum I2C acquisition service time %lu us\n", static_cast<unsigned long>(maxAcquisitionUs));
  output.printf("[#] Sensor wait %s (%u ticks), %lu sensor wakes, %lu timeout wakes (%s)\n",
                acquisitionWaitState(), static_cast<unsigned>(kAcquisitionWaitTicks),
                static_cast<unsigned long>(acquisitionSensorWakes), static_cast<unsigned long>(acquisitionTimeoutWakes),
                acquisitionWait == AcquisitionWait::ModeDefault ? "mode default" : "bench override");
  output.printf("[#] Max data-ready to first read, BMI323 %lu us, BMM350 %lu us, BMP581 %lu us\n",
                static_cast<unsigned long>(stats.maxImuReadLatencyUs), static_cast<unsigned long>(stats.maxMagReadLatencyUs),
                static_cast<unsigned long>(stats.maxBaroReadLatencyUs));
  const auto &battery = panel.battery();
  if (battery.valid) {
    output.printf("[#] Battery %.0f%%, %.2f V, %+.1f%%/h\n",
                  battery.percent, battery.voltage, battery.changePerHour);
  } else {
    output.printf("[#] Battery %s\n", panel.gaugeReady() ? "reading unavailable" :
                  panel.hasGauge() ? "MAX17048 wake pending" : "MAX17048 unavailable");
  }
  output.printf("[#] Battery shutdown %.2f V, restart %.2f V, USB power %s\n",
                Board::Power::kShutdownVoltage, Board::Power::kRestartVoltage,
                Board::Power::kUsbSense < 0 ? "unsensed" : externalPowerPresent() ? "present" : "absent");
  output.printf("[#] OLED requested %s, device %s, %lu display and %lu battery I2C errors, max panel service %lu us\n",
                oledEnabled ? "on" : "off", panel.hasDisplay() ? "ready" :
                panel.displayInitializing() ? "initializing" : "unavailable",
                static_cast<unsigned long>(panel.displayErrors()),
                static_cast<unsigned long>(panel.batteryErrors()),
                static_cast<unsigned long>(panel.maxServiceUs()));
  output.printf("[#] OLED frame I2C bytes sent since boot: %lu\n", static_cast<unsigned long>(panel.displayFrameBytes()));
  output.printf("[#] OLED 0x%02X probe failures %lu, last probe Wire status %u\n", Board::Panel::kOledAddress,
                static_cast<unsigned long>(panel.displayProbeFailures()), panel.displayProbeStatus());
  const auto &displayFailure = panel.displayFailure();
  if (displayFailure.operation)
    replyLine(output, kReplyText, "Last OLED error: %s (%d)", displayFailure.operation, displayFailure.detail);
  const auto &gaugeFailure = panel.gaugeFailure();
  if (gaugeFailure.operation)
    replyLine(output, kReplyText, "Last MAX17048 error: %s (%d)", gaugeFailure.operation, gaugeFailure.detail);
  if (lastPeripheralSleep.attempted) {
    const auto &report = lastPeripheralSleep;
    replyLine(output, kReplyText, "Last sleep preparation: BMI323 %d, BMM350 %d, BMP581 %d, gauge failure %u, OLED failure %u (%d)",
              report.sensors.imu, report.sensors.magnetometer, report.sensors.barometer,
              static_cast<unsigned>(report.gaugeFailed), static_cast<unsigned>(report.oledFailed), report.oledError);
    replyLine(output, kReplyText, "Last sleep preparation: I2C release failure %u, rail hold failure %u, GNSS/BLE timeouts %u/%u",
              static_cast<unsigned>(report.busReleaseFailed), static_cast<unsigned>(report.railHoldFailed),
              static_cast<unsigned>(report.gnssTimedOut), static_cast<unsigned>(report.bleTimedOut));
  }
  if (lastSleepCancellation) replyLine(output, kReplyText, "Last canceled sleep: %s", lastSleepCancellation);
  output.printf("[#] OLED brightness %u (%s)\n", static_cast<unsigned>(settings.oledContrast),
                panel.contrastApplied() ? "applied" : "pending");
  output.printf("[#] Panel/gauge I2C timeout %u ms (%s)\n", useShortPanelTimeout() ? 1U : 2U,
                panelTimeoutOverrideMs ? "bench override" : "default");
  output.printf("[#] Panel/gauge I2C service %s\n", panelServiceEnabled ? "enabled" : "paused (bench override)");
  const bool fusionExpected = measurementRunning && modeRunsFusion(settings.mode);
  output.printf("[#] Fusion %s, %lu skipped (%lu duplicate, %lu invalid), %lu timing gaps\n",
                !fusionExpected ? "idle" : !fusionReady ? "unavailable" : fusion.flags().startup ? "converging" : "running",
                static_cast<unsigned long>(fusionSkipped),
                static_cast<unsigned long>(fusionDuplicateTimestamps), static_cast<unsigned long>(fusionInvalidSamples),
                static_cast<unsigned long>(fusionGaps));
  output.printf("[#] Sensor calibration %s (%s). Fusion motion output setting %s.\n",
                settings.fusion.useCalibration ? "on" : "off", settings.fusion.useCalibration ? "FC" : "Fc",
                settings.fusion.motionOutput ? "on" : "off");
  const char *magnetic = !fusionExpected ? "idle" : !settings.fusion.useMagnetometer ? "disabled" :
                         !fusionReady || !fusion.hasFreshMagnetometer() ? "unavailable" :
                         fusion.diagnostics().magnetometerIgnored ? "rejected" : "used";
  output.printf("[#] Fusion magnetic feedback %s, %lu updates without a fresh field\n", magnetic,
                static_cast<unsigned long>(fusionMagMissing));
}

void handleTelemetryDecimation(const char *command, Print &output) {
  const bool usb = command[1] == 's';
  const char *argument = command + 3;
  auto &factor = usb ? settings.links.usbDecimation : settings.bleDecimation;
  if (*argument) {
    double value;
    if (!parseSettingsValues(argument, &value, 1) || !(value >= 1 && value <= UINT8_MAX) ||
        std::floor(value) != value) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Lsa<1..255> or Lba<1..255>.");
      return;
    }
    factor = static_cast<uint8_t>(value);
  }
  const int level = *argument ? LOG_LEVEL_INFO : kReplyText;
  replyLine(output, level, "%s sensor decimation %s%u", usb ? "USB" : "BLE", usb ? "Lsa" : "Lba", factor);
}

void handlePayloadEstimate(const char *command, Print &output) {
  const bool usb = command[1] == 's';
  const char *argument = command + 3;
  uint32_t &estimate = usb ? settings.usbPayloadBps : settings.blePayloadBps;
  if (*argument) {
    double value;
    if (!parseSettingsValues(argument, &value, 1) || !validLinkPayloadEstimate(value)) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Lsu or Lbu with 500..4000000 bytes/s.");
      return;
    }
    estimate = static_cast<uint32_t>(value);
  }
  replyLine(output, *argument ? LOG_LEVEL_INFO : kReplyText, "%s payload estimate %lu bytes/s",
            usb ? "USB" : "BLE", static_cast<unsigned long>(estimate));
}

void printNominalLinkRates(bool usb, Print &output) {
  const auto decimation = usb ? settings.links.usbDecimation : settings.bleDecimation;
  const double sensorRate = measurementRunning && modeHasMotionSensors(settings.mode)
                              ? static_cast<double>(imuRateHz(settings)) / decimation : 0.0;
  replyLine(output, kReplyText, "%s nominal sensor %.2f rows/s (%s%u), GNSS %u records/s",
            usb ? "USB" : "BLE", sensorRate, usb ? "Lsa" : "Lba", decimation,
            gnss.requestedOn() ? settings.gnssRateHz : 0U);
}

// A new device name is staged until the next
// radio start. Mode changes and automatic transmit power restart an active link.
void handleLinkCommand(const char *command, CommandReply &output, CommandSource source);
void handleLinkCommand(const char *command, CommandReply &output, CommandSource source) {
  auto &link = settings.links;
  double value;
  if (strcmp(command, "Lss") == 0) {
    printUsbTransportStatus(output);
  } else if (strcmp(command, "Lbs") == 0) {
    printBleTransportStatus(output);
    if (bleOn) output.printBleStats(ble);
    else if (!bleShutdownIncomplete) output.println("[#] BLE is stopped.");
  } else if (strcmp(command, "Lsr") == 0 || strcmp(command, "Lbr") == 0) {
    printNominalLinkRates(command[1] == 's', output);
  } else if (strncmp(command, "Lsa", 3) == 0 || strncmp(command, "Lba", 3) == 0) {
    handleTelemetryDecimation(command, output);
  } else if (strncmp(command, "Lsu", 3) == 0 || strncmp(command, "Lbu", 3) == 0) {
    handlePayloadEstimate(command, output);
  } else if (strcmp(command, "LB") == 0 || strcmp(command, "Lb") == 0) {
    if (bleShutdownIncomplete) {
      replyLine(output, LOG_LEVEL_ERROR, "BLE shutdown incomplete. Use x over USB to reboot.");
      return;
    }
    link.bleEnabled = command[1] == 'B';
    if (bleChange != BleChange::Idle || bleOn != static_cast<bool>(link.bleEnabled)) scheduleBleChange(source);
    replyLine(output, LOG_LEVEL_INFO, "BLE %s selected. Save with Ps for boot.", link.bleEnabled ? "start" : "stop");
  } else if (strncmp(command, "Lbn", 3) == 0) {
    const char *name = command + 3;
    while (*name == ' ' || *name == '\t') ++name;
    const size_t length = strlen(name);
    if (!validBleName(name, length)) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Lbn<name> with a nonempty printable ASCII name.");
      return;
    }
    const size_t kept = std::min(length, kBleNameMax);
    memcpy(link.bleName, name, kept);
    link.bleName[kept] = '\0';
    if (kept < length) {
      replyLine(output, LOG_LEVEL_WARN, "BLE name shortened to %u characters: %s. Lb then LB applies it. Ps saves it.",
                static_cast<unsigned>(kept), link.bleName);
    } else {
      replyLine(output, LOG_LEVEL_INFO, "BLE name %s. Lb then LB applies it. Ps saves it.", link.bleName);
    }
  } else if (strncmp(command, "Lbm", 3) == 0) {
    if (!parseSettingsValues(command + 3, &value, 1) || !(value >= 0 && value <= 3) ||
        std::floor(value) != value) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Lbm0 Fast, Lbm1 LowPower, Lbm2 LongRange, or Lbm3 Balanced.");
      return;
    }
    const bool restart = bleOn && static_cast<uint8_t>(ble.getMode()) != static_cast<uint8_t>(value);
    link.bleMode = static_cast<uint8_t>(value);
    if (restart) scheduleBleChange(source);
    replyLine(output, LOG_LEVEL_INFO, "BLE mode %s. %s", bleModeName(link.bleMode), restart ? "BLE will restart." : "Save with Ps.");
  } else if (strncmp(command, "Lbp", 3) == 0) {
    if (strcmp(command, "Lbpd") == 0) {
      const bool restart = bleOn && bleActivePower != kBlePowerAuto;
      link.blePower = kBlePowerAuto;
      if (restart) scheduleBleChange(source);
      replyLine(output, LOG_LEVEL_INFO, "BLE power set to mode default. %s",
                restart ? "BLE will restart." : "Save with Ps.");
    } else {
      if (!parseSettingsValues(command + 3, &value, 1) || !(value >= kBlePowerMin && value <= kBlePowerMax) ||
          std::floor(value) != value) {
        replyLine(output, LOG_LEVEL_ERROR, "Use Lbp<-24..9> in dBm or Lbpd for the mode default.");
        return;
      }
      const auto power = static_cast<int8_t>(value);
      if (bleOn && !applyBlePower(power)) {
        replyLine(output, LOG_LEVEL_ERROR, "BLE transmit power change failed. Send Lbs for status.");
        return;
      }
      link.blePower = power;
      replyLine(output, LOG_LEVEL_INFO, "BLE power requested %d dBm. Save with Ps.", link.blePower);
    }
  } else if (strncmp(command, "Ls", 2) == 0) {
    if (!parseSettingsValues(command + 2, &value, 1) ||
        !(value >= kMinSerialBaud && value <= kMaxSerialBaud) || std::floor(value) != value) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Ls<baud>, 9600 to 2000000.");
      return;
    }
    settings.hostSerialBaud = static_cast<uint32_t>(value);
    replyLine(output, LOG_LEVEL_INFO, "Host serial set to %lu baud for boot. Save with Ps.",
                  static_cast<unsigned long>(settings.hostSerialBaud));
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    replyLine(output, LOG_LEVEL_INFO, "Native USB CDC ignores the baud setting.");
#else
    replyLine(output, LOG_LEVEL_INFO, "Reboot with x after saving, then reconnect at the new baud rate.");
#endif
  } else if (strcmp(command, "Li") == 0 || strcmp(command, "LI") == 0) {
    const bool fast = command[1] == 'I';
    const uint32_t clockHz = fast ? kFastI2cHz : Board::I2c::kClockHz;
    if (!acquisition.setBusClock(Wire, clockHz)) {
      replyLine(output, LOG_LEVEL_ERROR, "I2C clock change failed. Send i for status.");
      return;
    }
    settings.fastI2c = fast;
    replyLine(output, LOG_LEVEL_INFO, "I2C clock set to %lu kHz. Save with Ps.", static_cast<unsigned long>(clockHz / 1000));
  } else if (strcmp(command, "Lq") == 0 || strcmp(command, "Lq0") == 0 ||
             strcmp(command, "Lq1") == 0 || strcmp(command, "Lqd") == 0) {
    if (command[2]) {
      acquisitionWait = command[2] == 'd' ? AcquisitionWait::ModeDefault :
                        command[2] == '1' ? AcquisitionWait::On : AcquisitionWait::Off;
      acquisitionSensorWakes = acquisitionTimeoutWakes = 0;
      acquisition.resetReadLatency();
    }
    replyLine(output, command[2] ? LOG_LEVEL_INFO : kReplyText, "Sensor wait %s (%s, current session).",
                acquisitionWaitState(),
                  acquisitionWait == AcquisitionWait::ModeDefault ? "mode default" : "bench override");
  } else if (strcmp(command, "Lir") == 0) {
    recoverSharedI2c(settings, measurementRunning && modeHasMotionSensors(settings.mode),
                     measurementRunning && modeHasBarometer(settings.mode), output, true);
  } else if (strcmp(command, "Lp") == 0 || strcmp(command, "Lp0") == 0 || strcmp(command, "Lp1") == 0) {
    if (command[2]) panelServiceEnabled = command[2] == '1';
    replyLine(output, command[2] ? LOG_LEVEL_INFO : kReplyText, "OLED I2C service %s. Battery polling remains active.",
                panelServiceEnabled ? "enabled" : "paused");
  } else if (strncmp(command, "Lw", 2) == 0) {
    if (!parseSettingsValues(command + 2, &value, 1) || (value != 0 && value != 1 && value != 2)) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Lw0 for the default, Lw1 for 1 ms, or Lw2 for 2 ms.");
      return;
    }
    panelTimeoutOverrideMs = static_cast<uint8_t>(value);
    replyLine(output, LOG_LEVEL_INFO, "Panel/gauge I2C timeout %u ms (%s, current session).",
                  useShortPanelTimeout() ? 1U : 2U, panelTimeoutOverrideMs ? "bench override" : "default");
  } else {
    replyLine(output, LOG_LEVEL_ERROR, "Invalid link command. Send ? for link commands.");
  }
}

void handleOledContrast(const char *argument, Print &output) {
  if (*argument) {
    double value;
    if (!parseSettingsValues(argument, &value, 1) ||
        !(value >= 0 && value <= UINT8_MAX) || std::floor(value) != value) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Oc to show OLED contrast or Oc<0..255> to set it.");
      return;
    }
    settings.oledContrast = static_cast<uint8_t>(value);
    panel.setContrast(settings.oledContrast);
  }
  replyLine(output, *argument ? LOG_LEVEL_INFO : kReplyText, "OLED contrast %u (%s). Save with Ps.",
            static_cast<unsigned>(settings.oledContrast), panel.contrastApplied() ? "applied" : "pending");
}

void handleDataCommand(const char *command, Print &output) {
  auto &mask = settings.links.dataLinks;
  if (command[1] != '\0' && command[2] != '\0') {
    replyLine(output, LOG_LEVEL_ERROR, "Use z, zs/zS for USB, zb/zB for BLE or za/zA for both.");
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
      replyLine(output, LOG_LEVEL_ERROR, "Use z, zs/zS for USB, zb/zB for BLE or za/zA for both.");
      return;
  }
  if (mask == 0) dataReporting = false;
  replyLine(output, LOG_LEVEL_INFO, "Data reporting %s. USB %s, BLE %s.", dataReporting ? "on" : "off",
                usbDataEnabled() ? "on" : "off",
                dataReporting && (mask & kDataBle) ? "on" : "off");
}

bool haveRecentImuSample() {
  return acquisition.isImuReady() && imuHealth.haveSample &&
         millis() - imuHealth.lastSampleMs < kMinimumSampleTimeoutMs;
}

void printImuSample(Print &output) {
  if (!haveRecentImuSample()) {
    replyLine(output, kReplyText, "No fresh BMI323 sample.");
    return;
  }
  const auto &sample = acquisition.lastImuSample();
  const auto &accel = sample.accelG.axis;
  const auto &gyro = sample.gyroDps.axis;
  replyLine(output, kReplyText, "BMI323 body accel |a| %.5f g | XYZ %.5f, %.5f, %.5f g",
                FusionVectorNorm(sample.accelG), accel.x, accel.y, accel.z);
  replyLine(output, kReplyText, "BMI323 body gyro |w| %.3f deg/s | XYZ %.3f, %.3f, %.3f deg/s",
                FusionVectorNorm(sample.gyroDps), gyro.x, gyro.y, gyro.z);
}

void printMagneticSample(Print &output) {
  const auto *magnetic = acquisition.magneticAt(micros());
  if (!magnetic) {
    replyLine(output, kReplyText, "No fresh BMM350 sample.");
    return;
  }
  const auto &field = magnetic->field.axis;
  replyLine(output, kReplyText, "BMM350 body |B| %.3f uT | XYZ %.3f, %.3f, %.3f uT",
                FusionVectorNorm(magnetic->field), field.x, field.y, field.z);
}

void printEulerSample(Print &output) {
  if (!modeRunsFusion(settings.mode)) {
    output.println("[#] Fusion is off in this mode. Select m5, m6 or m7.");
    return;
  }
  if (!fusionReady || !haveRecentImuSample()) {
    output.println("[#] No fresh Fusion attitude.");
    return;
  }
  const auto angles = fusion.eulerDegrees().angle;
  output.printf("[#] Fusion Euler roll %.2f, pitch %.2f, yaw %.2f deg%s\n",
                angles.roll, angles.pitch, angles.yaw, fusion.flags().startup ? " (converging)" : "");
  const auto &accel = fusion.motion().state().earthAccelerationMps2;
  output.printf("[#] Fusion residual acceleration |a| %.5f m/s^2 | NED %.5f, %.5f, %.5f m/s^2\n",
                FusionVectorNorm(accel), accel.axis.x, accel.axis.y, accel.axis.z);
}

void handleMotionCommand(const char *command, Print &output) {
  if (strcmp(command, "T") == 0) {
    if (!modeRunsFusion(settings.mode)) {
      output.println("[#] Fusion is off in this mode. Select m5, m6 or m7.");
      return;
    }
    output.printf("[#] Motion output %s.\n", settings.fusion.motionOutput ? "on" : "off");
    if (!fusionReady || !haveRecentImuSample()) {
      output.println("[#] No fresh motion data.");
      return;
    }
    const auto &motion = fusion.motion().state();
    const auto angles = fusion.eulerDegrees().angle;
    const auto gyro = gyroInNed(acquisition.lastImuSample().gyroDps);
    const auto &accel = motion.earthAccelerationMps2;
    const auto &velocity = motion.velocityMps.axis;
    const auto &position = motion.positionM.axis;
    output.printf("[#] Motion pose roll %.2f, pitch %.2f, yaw %.2f deg\n", angles.roll, angles.pitch, angles.yaw);
    output.printf("[#] Motion acceleration |a| %.4f m/s^2 | NED %.4f, %.4f, %.4f m/s^2\n",
                  FusionVectorNorm(accel), accel.axis.x, accel.axis.y, accel.axis.z);
    output.printf("[#] Motion angular rate |w| %.4f deg/s | NED %.4f, %.4f, %.4f deg/s\n",
                  FusionVectorNorm(gyro), gyro.axis.x, gyro.axis.y, gyro.axis.z);
    output.printf("[#] Motion NED velocity %.4f, %.4f, %.4f m/s\n", velocity.x, velocity.y, velocity.z);
    output.printf("[#] Motion NED position %.4f, %.4f, %.4f m\n", position.x, position.y, position.z);
    output.printf("[#] Motion state %s%s\n", fusionMoving ? "moving" : "not moving",
                  fusion.flags().startup ? " (Fusion converging)" : "");
  } else if (strcmp(command, "T0") == 0 || strcmp(command, "T1") == 0) {
    const bool enabled = command[1] == '1';
    if (settings.fusion.motionOutput != enabled) {
      settings.fusion.motionOutput = enabled;
    }
    replyLine(output, LOG_LEVEL_INFO, "Motion output %s. Send Ps to save.", enabled ? "on" : "off");
  } else if (strcmp(command, "Tz") == 0) {
    if (!fusionReady) {
      replyLine(output, LOG_LEVEL_ERROR, "Start Fusion in m5, m6 or m7 before zeroing motion.");
      return;
    }
    fusion.motion().reset();
    replyLine(output, LOG_LEVEL_INFO, "Motion velocity and position zeroed.");
  } else if (strcmp(command, "Ts") == 0) {
    printStillnessSettings(settings.stillness, output);
  } else if (strncmp(command, "Ts", 2) == 0) {
    double values[3];
    if (!parseSettingsValues(command + 2, values, 3) ||
        !(values[0] > 0 && values[0] <= FLT_MAX && values[1] > 0 && values[1] <= FLT_MAX &&
          values[2] >= 0 && values[2] <= kMaxStillQuietMs && std::floor(values[2]) == values[2])) {
      replyLine(output, LOG_LEVEL_ERROR, "Invalid stillness settings. Use Ts<g>,<deg/s>,<quiet ms>.");
      return;
    }
    const StillnessSettings next{static_cast<float>(values[0]), static_cast<float>(values[1]),
                                 static_cast<uint32_t>(values[2])};
    if (!validStillness(next)) {
      replyLine(output, LOG_LEVEL_ERROR, "Stillness thresholds are outside the numeric range.");
      return;
    }
    settings.stillness = next;
    replyLine(output, LOG_LEVEL_INFO, "Stillness settings updated. Send Ts to review or Ps to save.");
  } else {
    replyLine(output, LOG_LEVEL_ERROR, "Use T for motion, T0/T1 for output, Tz to zero, or Ts for stillness settings.");
  }
}

void saveCalibrationCapture(Print &output) {
  if (const char *error = calibrationCapture.save()) {
    replyLine(output, LOG_LEVEL_ERROR, "%s", error);
  } else {
    replyLine(output, LOG_LEVEL_INFO, "Saved %u pairs to /activity-calibration.csv. Send Ce over USB to export.",
                  static_cast<unsigned>(calibrationCapture.count()));
  }
}

CommandSource calibrationPromptSource = CommandSource::Usb;
uint32_t calibrationBleSession = 0;
uint8_t calibrationPromptPhase = 0;

OutputQueue &calibrationReplyQueue();
OutputQueue &calibrationReplyQueue() {
  if (calibrationPromptSource == CommandSource::Ble && bleChange == BleChange::Idle && bleSessionReady() &&
      calibrationBleSession == handledBleSessionChanges) {
    return bleOutput;
  }
  return usbOutput;
}

void printCalibrationGuide(const CalibrationCapture::Guide &guide, Print &output) {
  if (!guide.pose) return;
  output.printf("[#] Calibration step %u/%u. %s.\n", static_cast<unsigned>(guide.step),
                static_cast<unsigned>(CalibrationCapture::kStepCount),
                guide.holding ? "Hold still" : "Turn slowly");
  output.printf("[#] %s\n", guide.holding ? guide.pose->target : guide.pose->turn);
}

bool gravityAtLocation(double latitudeDeg, double ellipsoidHeightM, float &gravityMps2) {
  if (!(latitudeDeg >= -90.0 && latitudeDeg <= 90.0) || !(std::fabs(ellipsoidHeightM) <= FLT_MAX)) return false;
  gravityMps2 = UUtzinger_Motion::gravityAt(static_cast<float>(latitudeDeg), static_cast<float>(ellipsoidHeightM));
  return validLocalGravity(gravityMps2);
}

CalibrationCapture::CalibrationReference captureReference() {
  using Source = CalibrationCapture::CalibrationReference::Source;
  if (settings.calibrationSite.configured()) {
    const auto site = evaluateCalibrationSite(settings.calibrationSite);
    return {site.gravityMps2, Source::Site, site.magneticUt};
  }

  const auto status = gnss.status();
  float localGravity;
  if (gnss.requestedOn() && status.state == GnssReceiver::State::Receiving && status.havePvt &&
      millis() - status.receivedMs < GnssReceiver::kPvtTimeoutMs &&
      GnssReceiver::validPosition(status.pvt) && status.pvt.fixType >= 3 &&
      gravityAtLocation(status.pvt.lat * 1e-7, status.pvt.height * 1e-3, localGravity)) {
    return {localGravity, Source::Gnss};
  }
  return {settings.gravityMps2, Source::Settings};
}

void printCalibrationGravity(Print &output) {
  using Source = CalibrationCapture::CalibrationReference::Source;
  const auto reference = calibrationCapture.calibrationReference();
  const char *source = reference.source == Source::Site ? "configured site" :
                       reference.source == Source::Gnss ? "GNSS WGS-84" : "Fusion settings";
  output.printf("[#] Accelerometer target %.7f m/s^2 (%.7f g, %s).\n", reference.mps2,
                reference.mps2 / UUtzinger_Motion::kStandardGravity, source);
  if (reference.magneticUt > 0.0f) {
    output.printf("[#] Magnetometer target %.3f uT (WMM2025).\n", reference.magneticUt);
  }
}

void handleCalibrationSiteCommand(const char *command, Print &output) {
  auto &site = settings.calibrationSite;
  if (strcmp(command, "Cl0") == 0) {
    site = {};
    replyLine(output, LOG_LEVEL_INFO, "Calibration site cleared. Send Ps to save.");
    return;
  }
  if (command[2]) {
    double values[] = {0.0, 0.0, 0.0, CalibrationSite::kModelEpoch};
    const char *input = command + 2;
    const bool parsed = parseSettingsValues(input, values, 4) ||
                        parseSettingsValues(input, values, 3) ||
                        parseSettingsValues(input, values, 2);
    bool representable = parsed;
    for (double value : values) representable = representable && std::fabs(value) <= FLT_MAX;
    if (!representable) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Cl<latitude>,<longitude>[,<ellipsoid_height_m>[,<decimal_year>]].");
      return;
    }
    const CalibrationSite next{static_cast<float>(values[0]), static_cast<float>(values[1]),
                               static_cast<float>(values[2]), static_cast<float>(values[3])};
    if (!next.valid()) {
      replyLine(output, LOG_LEVEL_ERROR, "Invalid site. Check coordinates, WMM2025 year (2025 to 2030), and height.");
      return;
    }
    site = next;
    replyLine(output, LOG_LEVEL_INFO, "Calibration site set. Send Cl to review or Ps to save.");
    return;
  }
  if (!site.configured()) {
    output.println("[#] No calibration site configured. Send ? for Cl syntax.");
    return;
  }
  const auto expected = evaluateCalibrationSite(site);
  output.printf("[#] Site %.7f, %.7f, ellipsoid height %.2f m, year %.4f.\n",
                site.latitudeDeg, site.longitudeDeg, site.heightM, site.decimalYear);
  output.printf("[#] Gravity %.7f m/s^2. WMM2025 total field %.3f uT.\n",
                expected.gravityMps2, expected.magneticUt);
  output.printf("[#] WMM2025 NED %.3f, %.3f, %.3f uT. Declination %.2f deg, inclination %.2f deg.\n",
                expected.northUt, expected.eastUt, expected.downUt, expected.declinationDeg, expected.inclinationDeg);
}

void printCalibrationFitResults(Print &output) {
  printCalibrationGravity(output);
  const auto &selection = calibrationCapture.accelSelection();
  output.printf("[#] Accelerometer: %u/%u steady holds, %u distinct poses, %u/6 axis directions covered.\n",
                static_cast<unsigned>(selection.usableHolds), static_cast<unsigned>(CalibrationCapture::kStepCount),
                static_cast<unsigned>(selection.count), static_cast<unsigned>(__builtin_popcount(selection.faceMask)));
  const auto &accel = calibrationCapture.accelFitResult();
  using AccelStatus = CalibrationCapture::AccelFitStatus;
  switch (accel.status) {
    case AccelStatus::TooFewPoses: output.println("[#] Accelerometer fit needs at least 6 distinct poses."); break;
    case AccelStatus::IllConditioned: output.printf("[#] Accelerometer fit ill-conditioned (QR %.3g).\n", accel.condition); break;
    case AccelStatus::InvalidModel: output.println("[#] Accelerometer fit did not yield a valid ellipsoid."); break;
    case AccelStatus::Ready:
      output.printf("[#] Accelerometer candidate. RMS %.5g g, peak %.5g g, QR condition %.3g.\n",
                    accel.rmsG, accel.peakG, accel.condition);
      printCoefficients(output, "Fao", accel.offsetG.array, 3);
      printCoefficients(output, "Fas", accel.sensitivity.array, 3);
      output.printf("[#] Fgr%.7f\n", calibrationCapture.calibrationReference().mps2);
      break;
  }

  const auto &mag = calibrationCapture.magFitResult();
  using MagStatus = CalibrationCapture::MagFitStatus;
  switch (mag.status) {
    case MagStatus::NoSamples: output.println("[#] No magnetometer samples."); break;
    case MagStatus::TooFewSamples: output.println("[#] Magnetometer fit needs at least 10 samples."); break;
    case MagStatus::AwaitingSolver: output.println("[#] Magnetometer fit awaiting solver."); break;
    case MagStatus::IllConditioned: output.printf("[#] Magnetometer fit ill-conditioned (QR %.3g).\n", mag.condition); break;
    case MagStatus::SolverFailed: output.println("[#] Magnetometer solver failed."); break;
    case MagStatus::InvalidModel: output.println("[#] Magnetometer fit did not yield a valid ellipsoid."); break;
    case MagStatus::Disturbed:
      output.printf("[#] Magnetometer fit flagged a sustained disturbance (%u downweighted of %u).\n",
                    static_cast<unsigned>(mag.downweighted), static_cast<unsigned>(mag.samples));
      break;
    case MagStatus::OutOfMemory: output.println("[#] Not enough RAM for the magnetometer residuals."); break;
    case MagStatus::Ready:
      output.printf("[#] Magnetometer candidate. %u samples, %u downweighted, %u/8 octants, QR condition %.3g.\n",
                    static_cast<unsigned>(mag.samples), static_cast<unsigned>(mag.downweighted),
                    static_cast<unsigned>(__builtin_popcount(mag.octantMask)), mag.condition);
      output.printf("[#] Field %.4g uT, RMS %.4g uT, peak %.4g uT.\n", mag.model.fieldUt, mag.rmsUt, mag.peakUt);
      if (calibrationCapture.calibrationReference().magneticUt > 0.0f) {
        output.printf("[#] Volume-preserving fit field %.4g uT before WMM2025 scaling.\n", mag.volumePreservingFieldUt);
      }
      printCoefficients(output, "Fmo", mag.model.hardIronUt.array, 3);
      output.println("[#] Fms1,1,1");
      printCoefficients(output, "Fmm", mag.model.softIron.array, 9);
      break;
  }
}

void handleCalibrationCommand(const char *command, Print &output, CommandSource source) {
  if (strcmp(command, "C") == 0) {
    if (calibrationCapture.recording()) {
      const uint32_t nowUs = micros();
      output.printf("[#] Calibration capture: %lu s remaining, %u pairs.\n",
                    static_cast<unsigned long>(calibrationCapture.remainingSeconds(nowUs)),
                    static_cast<unsigned>(calibrationCapture.count()));
      printCalibrationGravity(output);
      printCalibrationGuide(calibrationCapture.guide(nowUs), output);
    } else if (calibrationCapture.pendingSave()) {
      output.printf("[#] %u pairs in RAM. Send Cw to save or Ce over USB to export.\n",
                    static_cast<unsigned>(calibrationCapture.count()));
      printCalibrationFitResults(output);
    } else if (calibrationCapture.count()) {
      output.printf("[#] Last capture saved with %u pairs. Send Ce over USB to export.\n",
                    static_cast<unsigned>(calibrationCapture.count()));
      printCalibrationFitResults(output);
    } else {
      output.println("[#] No capture running. Send C1 to start or Ce over USB to export a saved capture.");
    }
  } else if (strncmp(command, "Cl", 2) == 0) {
    handleCalibrationSiteCommand(command, output);
  } else if (strcmp(command, "C1") == 0) {
    if (!measurementRunning || !acquisition.isReady()) {
      replyLine(output, LOG_LEVEL_ERROR, "Start a Body Sensors or Fusion mode before calibration capture.");
    } else {
      const auto reference = captureReference();
      const uint32_t nowUs = micros();
      if (const char *error = calibrationCapture.start(nowUs, reference)) {
        replyLine(output, LOG_LEVEL_ERROR, "%s", error);
        return;
      }
      calibrationPromptSource = source;
      calibrationBleSession = handledBleSessionChanges;
      const auto guide = calibrationCapture.guide(nowUs);
      calibrationPromptPhase = guide.phase();
      panelTextDirty = true;
      output.println("[#] Capturing for 120 s. Follow the turn and hold prompts. Send C for progress.");
      printCalibrationGravity(output);
      printCalibrationGuide(guide, output);
    }
  } else if (strcmp(command, "C0") == 0) {
    if (calibrationCapture.exporting()) {
      replyLine(output, LOG_LEVEL_WARN, "Wait for the USB calibration export to finish.");
    } else {
      calibrationCapture.discard();
      panelTextDirty = true;
      replyLine(output, LOG_LEVEL_INFO, "Calibration RAM capture cleared.");
    }
  } else if (strcmp(command, "Cw") == 0) {
    saveCalibrationCapture(output);
  } else if (strcmp(command, "Ce") == 0) {
    if (source != CommandSource::Usb) {
      replyLine(output, LOG_LEVEL_ERROR, "Send Ce over USB to export the calibration CSV.");
    } else if (const char *error = calibrationCapture.startExport()) {
      replyLine(output, LOG_LEVEL_ERROR, "%s", error);
    } else {
      output.println("# CALIBRATION CSV BEGIN");
    }
  } else {
    replyLine(output, LOG_LEVEL_ERROR, "Use C1 to start, C for status, Cl for site, C0 to discard RAM, Cw to save, or Ce to export.");
  }
}

void serviceCalibrationCapture() {
  const uint32_t nowUs = micros();
  if (calibrationCapture.finishIfDue(nowUs)) {
    panelTextDirty = true;
    commandReply.clear();
    if (!calibrationCapture.count()) {
      replyLine(commandReply, LOG_LEVEL_WARN, "Calibration capture finished without any paired readings.");
    } else {
      saveCalibrationCapture(commandReply);
      printCalibrationFitResults(commandReply);
    }
    commandReply.enqueue(calibrationReplyQueue());
  } else {
    const auto guide = calibrationCapture.guide(nowUs);
    if (guide.pose && guide.phase() != calibrationPromptPhase) {
      auto &queue = calibrationReplyQueue();
      if (outputRoom(queue) >= kUsbReplyBytes + 192) {
        commandReply.clear();
        printCalibrationGuide(guide, commandReply);
        commandReply.enqueue(queue);
        calibrationPromptPhase = guide.phase();
        panelTextDirty = true;
      }
    }
  }
  if (!calibrationCapture.exporting()) return;
  if (!usbHostReady) return;
  constexpr size_t kExportChunk = 256;
  if (outputRoom(usbOutput) < kUsbReplyBytes + kExportChunk) return;
  char chunk[kExportChunk];
  const size_t count = calibrationCapture.readExport(chunk, sizeof(chunk));
  if (count) {
    usbOutput.push(chunk, count);
  } else {
    const char *end = calibrationCapture.exportComplete() ? "# CALIBRATION CSV END\n" : "# CALIBRATION CSV INCOMPLETE\n";
    usbOutput.push(end, strlen(end));
    calibrationCapture.endExport();
  }
}

// Trim spaces and tabs and send the reply to the transport that supplied the command.
void processCommand(const char *input, CommandReply &output, CommandSource source);
void processCommand(const char *input, CommandReply &output, CommandSource source) {
  while (*input == ' ' || *input == '\t') ++input;
  if (*input == '\0') return;

  if (input[1] == '\0') {
    switch (*input) {
      case '?': printHelp(output); return;
      case 'H': printTelemetryHeaders(output); return;
      case 'i': printSystemInfo(output); return;
      case 's': printMeasurementState(output); printSettings(settings, output); return;
      case 'I': printImuSample(output); return;
      case 'M': printMagneticSample(output); return;
      case 'F': printEulerSample(output); return;
      case 'O':
      case 'o':
        oledEnabled = *input == 'O';
        panel.requestDisplayPower(oledEnabled);
        replyLine(output, LOG_LEVEL_INFO, "OLED %s requested for this session.", oledEnabled ? "on" : "off");
        return;
      case '.':
      case '>':
      case '<': handleMeasurementCommand(input, output); return;
      case 'x':
        reportingBeforeReboot = dataReporting;
        gnssBeforeReboot = gnss.requestedOn();
        dataReporting = false;
        rebootPending = true;
        scheduleBleChange(source);
        rebootRequestedMs = millis();
        replyLine(output, LOG_LEVEL_INFO, "Rebooting.");
        return;
    }
  }
  if (*input == 'm' || *input == 'A') {
    handleMeasurementCommand(input, output);
    return;
  }
  if (*input == 'z') {
    handleDataCommand(input, output);
    return;
  }
  if (strncmp(input, "Oc", 2) == 0) {
    handleOledContrast(input + 2, output);
    return;
  }
  if (*input == 'L') {
    handleLinkCommand(input, output, source);
    return;
  }
  if (*input == 'l') {
    if (input[1] == '\0') {
      replyLine(output, kReplyText, "Log level %d.", logGetLevel());
      return;
    }
    double level;
    if (parseSettingsValues(input + 1, &level, 1) && level >= 0 && level <= LOG_LEVEL_NONE &&
        std::floor(level) == level) {
      settings.links.logLevel = static_cast<uint8_t>(level);
      logSetLevel(settings.links.logLevel);
      replyLine(output, LOG_LEVEL_INFO, "Log level %u. Save with Ps.", static_cast<unsigned>(settings.links.logLevel));
    } else {
      replyLine(output, LOG_LEVEL_ERROR, "Use l<0..5> for debug through none.");
    }
    return;
  }
  if (*input == 'P') {
    handlePersistenceCommand(input, output, source);
    return;
  }
  if (*input == 'Q') {
    handleBarometerCommand(input, output);
    return;
  }
  if (*input == 'G') {
    handleGnssCommand(input, output);
    return;
  }
  if (*input == 'T') {
    handleMotionCommand(input, output);
    return;
  }
  if (*input == 'C') {
    handleCalibrationCommand(input, output, source);
    return;
  }
  if (*input == 'F') {
    if (strcmp(input, "Fs") == 0) {
      printFusionSettings(settings, output);
      return;
    }
    Settings next = settings;
    if (!editFusionSettings(input, next)) {
      replyLine(output, LOG_LEVEL_ERROR, "Invalid Fusion setting. Send ? for choices.");
    } else if (applySettings(next, output)) {
      replyLine(output, LOG_LEVEL_INFO, "Fusion settings applied. Send Fs to review or Ps to save.");
    }
    return;
  }
  if (*input == 'R' || *input == 'I' || *input == 'M') {
    Settings next = settings;
    if (!editEngineeringSettings(input, next)) {
      replyLine(output, LOG_LEVEL_ERROR, "Invalid sensor command. Send ? for choices.");
    } else if (applySettings(next, output)) {
      replyLine(output, LOG_LEVEL_INFO, "Sensor settings applied. Send s to review or Ps to save.");
    }
    return;
  }
  replyLine(output, LOG_LEVEL_ERROR, "Unknown command. Send ? for help.");
}

// A separate reader retains partial lines on each link. Reserve room for
// the whole reply before reading commands from that link.
void serviceCommands(Stream &stream, CommandReader &reader, OutputQueue &queue, CommandSource source);
void serviceCommands(Stream &stream, CommandReader &reader, OutputQueue &queue, CommandSource source) {
  if (outputRoom(queue) < kUsbReplyBytes) return;
  char line[kCommandBufferSize];
  const auto result = reader.pollResult(stream, line, sizeof(line), kCommandBytesPerPass);
  if (result == CommandReader::Result::Pending) return;
  // A BLE peer can change while the reader is consuming its RX ring.
  if (source == CommandSource::Ble && bleSessionChanges.load() != handledBleSessionChanges) return;

  commandReply.clear();
  if (result == CommandReader::Result::Rejected) {
    replyLine(commandReply, LOG_LEVEL_ERROR, "Invalid or oversized command. Send ? for help.");
  } else {
    size_t length = strlen(line);
    while (length > 0 && (line[length - 1] == ' ' || line[length - 1] == '\t')) {
      --length;
    }
    if (length == 0) return;
    line[length] = '\0';
    processCommand(line, commandReply, source);
  }
  commandReply.enqueue(queue);
}

void refreshUsbSession() {
  usbHostReady = Serial;
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  usbBusPresent = usbHostReady || Serial.isPlugged();
#else
  usbBusPresent = usbHostReady;
#endif
  if (usbBusPresent) {
    usbDetachPending = false;
    usbSessionActive = true;
  } else if (usbSessionActive) {
    const uint32_t now = millis();
    if (!usbDetachPending) {
      usbDetachPending = true;
      usbDetachStartedMs = now;
    } else if (now - usbDetachStartedMs >= kUsbDetachMs) {
      usbSessionActive = false;
      usbReader.reset();
      usbOutput.clear();
      calibrationCapture.endExport();
      firmwareDiagnostics.resetSession();
      bleDiagnostics.resetSession();
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
      Serial.flush(); // With HWCDC detached, discard its pending transmit bytes.
      for (int pending = Serial.available(); pending > 0; --pending) Serial.read();
#endif
      ++usbQueueResets;
    }
  }
}

// Hand off only the bytes USB has room for. A short write leaves the suffix queued.
void drainUsbOutput() {
  if (usbOutput.available() == 0 || !Serial) return;
  const int room = Serial.availableForWrite();
  if (room <= 0) return;
  char chunk[kUsbWriteBytesPerPass];
  const size_t limit = min(static_cast<size_t>(room), sizeof(chunk));
  const size_t pending = usbOutput.peek(chunk, limit);
  if (pending == 0) return;
  const size_t sent = Serial.write(reinterpret_cast<const uint8_t *>(chunk), pending);
  usbOutput.consume(sent);
}

// Hand off only as many BLE bytes as the library can accept without waiting.
void drainBleOutput() {
  if (!bleOn || bleChange == BleChange::ClosePeer) return;
  if (!ble.isSubscribed() || bleSessionReady()) ble.update();
  if (!bleSessionReady() || !ble.writeReady()) return;
  char chunk[kUsbWriteBytesPerPass];
  const size_t pending = bleOutput.peek(chunk, min(ble.writeAvailable(), sizeof(chunk)));
  if (pending != 0) {
    const size_t sent = ble.writeNonBlocking(reinterpret_cast<const uint8_t *>(chunk), pending);
    if (sent) bleSessionWrote = true;
    bleOutput.consume(sent);
  }
}

constexpr gpio_num_t kRtcButton = static_cast<gpio_num_t>(Board::kWakeButton);
constexpr gpio_num_t kRtcGnssEnable = static_cast<gpio_num_t>(GnssBoard::kPowerEnable);
constexpr uint32_t kGnssSleepTimeoutMs = 3000;
constexpr uint32_t kSleepNoticeMs = 150;
constexpr uint32_t kBatteryStartupSampleMs = 1100;
constexpr uint32_t kBatteryLowConfirmMs = ActivityPanel::kBatteryIntervalMs;
constexpr uint32_t kBatterySampleMaxAgeMs = ActivityPanel::kBatteryIntervalMs + 1000;
bool batteryLowTracking = false;
bool waitingForBatteryPoweredSample = false;
uint32_t batteryLowSinceMs = 0;
uint32_t batteryLowLastMs = 0;
bool buttonRawPressed = false;
bool buttonPressed = false;
bool ignoreButtonRelease = false;
uint32_t buttonChangedMs = 0;
uint32_t buttonPressedMs = 0;
enum class PanelPage : uint8_t { Overview, Pressure, Fusion, Gnss, GnssClock, Battery, Acceleration, Gyroscope, Magnetometer,
                                 GnssVelocity, Count };
PanelPage panelPage = PanelPage::Overview;
bool panelSleepPrompt = false;
uint32_t panelRefreshMs = 0;
constexpr uint32_t kPanelRefreshMs = 1000;
constexpr float kLowBatteryPercent = 10.0f;

const char *panelSensorState(bool expected, bool ready, const SensorHealth &health);
const char *panelSensorState(bool expected, bool ready, const SensorHealth &health) {
  if (!expected) return "OFF";
  if (!ready || health.fault) return "ERR";
  if (!health.haveSample) return "WAIT";
  return millis() - health.lastSampleMs < kMinimumSampleTimeoutMs ? "RUN" : "STALE";
}

const char *panelGnssState(const GnssReceiver::Status &status, uint32_t now) {
  if (!gnss.requestedOn()) return "OFF";
  using State = GnssReceiver::State;
  if (status.state == State::NoResponse || status.state == State::ConfigError) return "ERR";
  if (status.state != State::Receiving) return "WAIT";
  if (status.havePvt && now - status.receivedMs < GnssReceiver::kPvtTimeoutMs) {
    return GnssReceiver::validPosition(status.pvt) ? "FIX" : "NO FIX";
  }
  return now - status.stateSinceMs >= GnssReceiver::kPvtTimeoutMs ? "ERR" : "WAIT";
}

void renderPressurePage(ActivityPanelText &text) {
  auto &lines = text.lines;
  const bool active = measurementRunning && modeHasBarometer(settings.mode);
  const bool faulty = !acquisition.isBarometerReady() || baroHealth.fault;
  const auto *sample = active && !faulty ? acquisition.recentBarometer() : nullptr;
  const bool zeroed = zeroPressureMbar > 0;
  snprintf(lines[0], sizeof(lines[0]), "Pressure %s", zeroed ? "zeroed" : "absolute");
  if (!sample) {
    snprintf(lines[1], sizeof(lines[1]), "%s",
             !active ? "Barometer off" : faulty ? "Barometer error" : "Waiting for sample");
    return;
  }
  const auto value = barometerReadout(sample->pressurePa);
  snprintf(lines[1], sizeof(lines[1]), "%s %.2f mbar", zeroed ? "dP" : "P", value.pressureMbar);
  snprintf(lines[2], sizeof(lines[2]), "%s %.2f m", zeroed ? "dAlt" : "Alt", value.altitudeM);
  snprintf(lines[3], sizeof(lines[3]), "Temp %.2f C", sample->temperatureC);
}

void formatOledNumber(char *buffer, size_t size, float value, int wholeDigits, int precision, bool signedValue) {
  const int width = wholeDigits + 1 + precision + (signedValue ? 1 : 0);
  const int written = snprintf(buffer, size, signedValue ? "%+0*.*f" : "%0*.*f", width, precision, value);
  if (!std::isfinite(value) || written != width || static_cast<size_t>(written) >= size) {
    snprintf(buffer, size, "%*s", width, "---");
  }
}

void renderFusionPage(ActivityPanelText &text, uint32_t now) {
  auto &lines = text.lines;
  const bool active = measurementRunning && modeRunsFusion(settings.mode);
  if (!active || !fusionReady || !imuHealth.haveSample || imuHealth.fault ||
      now - imuHealth.lastSampleMs >= kMinimumSampleTimeoutMs) {
    snprintf(lines[0], sizeof(lines[0]), "Fusion");
    snprintf(lines[1], sizeof(lines[1]), "%s",
             !active ? "Fusion off" : imuHealth.fault ? "IMU error" : "Waiting for Fusion");
    return;
  }
  const auto angles = fusion.eulerDegrees().angle;
  const float values[] = {angles.roll, angles.pitch, angles.yaw};
  const char *labels[] = {"Roll", "Pitch", "Yaw"};
  for (size_t axis = 0; axis < 3; ++axis) {
    char number[12];
    formatOledNumber(number, sizeof(number), values[axis], 3, 1, true);
    snprintf(lines[axis], sizeof(lines[axis]), "%-5s %s deg", labels[axis], number);
  }
  if (!fusion.flags().startup && fusion.hasFreshMagnetometer() &&
      !fusion.diagnostics().magnetometerIgnored && std::isfinite(angles.yaw)) {
    const long yawTenths = std::lround(angles.yaw * 10.0f);
    const long headingTenths = (yawTenths + 3600) % 3600;
    snprintf(lines[3], sizeof(lines[3]), "Mag hdg %.1f deg", headingTenths / 10.0);
  } else {
    const char *heading = !settings.fusion.useMagnetometer ? "off" : fusion.flags().startup ? "settling" : "--";
    snprintf(lines[3], sizeof(lines[3]), "Mag hdg %s", heading);
  }
}

void renderGnssPage(ActivityPanelText &text, uint32_t now, bool showVelocity) {
  auto &lines = text.lines;
  const auto status = gnss.status();
  const char *state = panelGnssState(status, now);
  if (strcmp(state, "FIX") == 0) {
    if (showVelocity) {
      const auto velocity = gnssVelocityMps(status.pvt);
      char speed[16];
      char accuracy[16];
      snprintf(speed, sizeof(speed), "%.3g", velocity.magnitude());
      snprintf(accuracy, sizeof(accuracy), "%.3g", status.pvt.sAcc / 1000.0);
      snprintf(lines[0], sizeof(lines[0]), "V%.8s sA%.8s", speed, accuracy);
      snprintf(lines[1], sizeof(lines[1]), "N %+.6g m/s", velocity.north);
      snprintf(lines[2], sizeof(lines[2]), "E %+.6g m/s", velocity.east);
      snprintf(lines[3], sizeof(lines[3]), "D %+.6g m/s", velocity.down);
      return;
    }
    snprintf(lines[0], sizeof(lines[0]), "GNSS LOCKED  SV %u", static_cast<unsigned>(status.pvt.numSV));
    snprintf(lines[1], sizeof(lines[1]), "Lat %+.6f", status.pvt.lat / 1e7);
    snprintf(lines[2], sizeof(lines[2]), "Lon %+.6f", status.pvt.lon / 1e7);
    snprintf(lines[3], sizeof(lines[3]), "MSL alt %.1f m", status.pvt.hMSL / 1000.0);
    return;
  }
  snprintf(lines[0], sizeof(lines[0]), "%s", showVelocity ? "GNSS velocity" : "GNSS UNLOCKED");
  if (strcmp(state, "NO FIX") == 0) {
    snprintf(lines[1], sizeof(lines[1]), "Satellites used %u", static_cast<unsigned>(status.pvt.numSV));
  } else {
    snprintf(lines[1], sizeof(lines[1]), "%s", !gnss.requestedOn() ? "Receiver off (G1)" :
             strcmp(state, "ERR") == 0 ? "No fresh GNSS data" : "Waiting for receiver");
  }
}

void renderGnssClockPage(ActivityPanelText &text, uint32_t now) {
  text.layout = ActivityPanelText::Layout::Clock;
  const auto status = gnss.status();
  if (strcmp(panelGnssState(status, now), "FIX") != 0) {
    snprintf(text.lines[0], sizeof(text.lines[0]), "GNSS NO LOCK");
    return;
  }
  const auto &pvt = status.pvt;
  if (!pvt.valid.bits.validDate || !pvt.valid.bits.validTime || pvt.year > 9999) {
    snprintf(text.lines[0], sizeof(text.lines[0]), "UTC UNAVAILABLE");
    return;
  }
  snprintf(text.lines[0], sizeof(text.lines[0]), "%02u:%02u:%02u", static_cast<unsigned>(pvt.hour),
           static_cast<unsigned>(pvt.min), static_cast<unsigned>(pvt.sec));
  snprintf(text.lines[1], sizeof(text.lines[1]), "%04u-%02u-%02u-Z", static_cast<unsigned>(pvt.year),
           static_cast<unsigned>(pvt.month), static_cast<unsigned>(pvt.day));
}

void renderBodyVector(ActivityPanelText &text, const char *label, const char *unit, FusionVector vector,
                      int wholeDigits, int precision) {
  auto &lines = text.lines;
  char number[12];
  formatOledNumber(number, sizeof(number), FusionVectorNorm(vector), wholeDigits, precision, false);
  snprintf(lines[0], sizeof(lines[0]), "%s %s %s", label, number, unit);
  for (size_t axis = 0; axis < 3; ++axis) {
    formatOledNumber(number, sizeof(number), vector.array[axis], wholeDigits, precision, true);
    snprintf(lines[axis + 1], sizeof(lines[axis + 1]), "%c %s", "XYZ"[axis], number);
  }
}

void renderImuVectorPage(ActivityPanelText &text, bool gyro) {
  if (haveRecentImuSample() && !imuHealth.fault) {
    const auto &sample = acquisition.lastImuSample();
    if (gyro) renderBodyVector(text, "|Gyr|", "deg/s", sample.gyroDps, 4, 2);
    else renderBodyVector(text, "|Accel|", "g", sample.accelG, 2, 3);
  } else {
    snprintf(text.lines[0], sizeof(text.lines[0]), "%s", gyro ? "Gyroscope" : "Accelerometer");
    snprintf(text.lines[1], sizeof(text.lines[1]), "%s", "No fresh BMI323 data");
  }
}

void renderMagneticPage(ActivityPanelText &text, uint32_t nowUs) {
  const auto *magnetic = acquisition.magneticAt(nowUs);
  if (magnetic && !magHealth.fault) {
    renderBodyVector(text, "|Mag|", "uT", magnetic->field, 4, 2);
  } else {
    snprintf(text.lines[0], sizeof(text.lines[0]), "Magnetometer");
    snprintf(text.lines[1], sizeof(text.lines[1]), "No fresh BMM350 data");
  }
}

void renderBatteryPage(ActivityPanelText &text, uint32_t now) {
  const auto &battery = panel.battery();
  const bool fresh = battery.valid && now - panel.batterySampleMs() < 2 * ActivityPanel::kBatteryIntervalMs;
  const char* unavailable = fresh ? nullptr : !panel.hasGauge() ? "Gauge unavailable" :
                            panel.batterySampleMs() ? "Battery stale" : "No valid reading";
  const auto page = MediBrickPanel::batteryPage(battery.percent, battery.voltage, battery.changePerHour, unavailable);
  memcpy(text.lines, page.lines, sizeof text.lines);
  if (page.fill >= 0) {
    text.layout = ActivityPanelText::Layout::Battery;
    text.batteryFill = static_cast<uint8_t>(page.fill);
    text.chargeBarPixels = static_cast<int8_t>(page.rateFill);
  }
}

// Build the 128x32 screen from cached state so drawing never performs sensor reads.
void refreshPanelText(uint32_t now, bool sleepPrompt) {
  ActivityPanelText text{};
  auto &lines = text.lines;
  const auto &battery = panel.battery();
  const uint32_t nowUs = micros();
  const auto guide = calibrationCapture.guide(nowUs);
  if (sleepPending) {
    snprintf(lines[0], sizeof(lines[0]), "%s", lowBatterySleep ? "LOW BATTERY" : "Going to sleep");
    snprintf(lines[1], sizeof(lines[1]), "%s", lowBatterySleep ? "Connect USB charge" : "Press D12 to wake");
  } else if (sleepPrompt) {
    snprintf(lines[0], sizeof(lines[0]), "Release button");
    snprintf(lines[1], sizeof(lines[1]), "to go to sleep");
  } else if (guide.pose) {
    snprintf(lines[0], sizeof(lines[0]), "Cal %02u/%02u  %3lu s",
             static_cast<unsigned>(guide.step), static_cast<unsigned>(CalibrationCapture::kStepCount),
             static_cast<unsigned long>(calibrationCapture.remainingSeconds(nowUs)));
    snprintf(lines[1], sizeof(lines[1]), "%s", guide.holding ? "Hold still" : "Turn slowly");
    snprintf(lines[2], sizeof(lines[2]), "%s", guide.holding ? guide.pose->target : guide.pose->oledLine1);
    if (!guide.holding) snprintf(lines[3], sizeof(lines[3]), "%s", guide.pose->oledLine2);
  } else if (panelPage == PanelPage::Pressure) {
    renderPressurePage(text);
  } else if (panelPage == PanelPage::Fusion) {
    renderFusionPage(text, now);
  } else if (panelPage == PanelPage::Gnss || panelPage == PanelPage::GnssVelocity) {
    renderGnssPage(text, now, panelPage == PanelPage::GnssVelocity);
  } else if (panelPage == PanelPage::GnssClock) {
    renderGnssClockPage(text, now);
  } else if (panelPage == PanelPage::Battery) {
    renderBatteryPage(text, now);
  } else if (panelPage == PanelPage::Acceleration || panelPage == PanelPage::Gyroscope) {
    renderImuVectorPage(text, panelPage == PanelPage::Gyroscope);
  } else if (panelPage == PanelPage::Magnetometer) {
    renderMagneticPage(text, nowUs);
  } else {
    const bool motionSensorsExpected = measurementRunning && modeHasMotionSensors(settings.mode);
    const bool barometerExpected = measurementRunning && modeHasBarometer(settings.mode);
    const bool batteryFresh = battery.valid && now - panel.batterySampleMs() < 2 * ActivityPanel::kBatteryIntervalMs;
    const char* imu = panelSensorState(motionSensorsExpected, acquisition.isImuReady(), imuHealth);
    const char* mag = panelSensorState(motionSensorsExpected, acquisition.isMagnetometerReady(), magHealth);
    const char* baro = panelSensorState(barometerExpected, acquisition.isBarometerReady(), baroHealth);
    const char* gps = panelGnssState(gnss.status(), now);
    const bool running = !strcmp(imu, "RUN") || !strcmp(baro, "RUN") || !strcmp(gps, "FIX");
    const bool fault = !strcmp(imu, "ERR") || !strcmp(baro, "ERR") || !strcmp(gps, "ERR");
    const bool stale = !strcmp(imu, "STALE") || !strcmp(baro, "STALE");
    const char* run = settings.mode == MeasurementMode::Off ? "OFF" :
                      !measurementRunning && !gnss.requestedOn() ? "PAUSE" :
                      running ? "RUN" : fault ? "ERR" : stale ? "STALE" : "WAIT";
    char mode[8];
    snprintf(mode, sizeof mode, "m%u", static_cast<unsigned>(settings.mode));
    MediBrickPanel::statusHeader(lines[0], mode, run, batteryFresh, battery.percent);
    MediBrickPanel::statusLinks(lines[1], usbHostReady, bleSubscribed ? "LINK" : bleOn ? ble.isConnected() ? "CONN" : "ADV" : "OFF");
    snprintf(lines[2], sizeof lines[2], "IMU %-5s MAG %s", imu, mag);
    if (batteryFresh && battery.percent < kLowBatteryPercent) snprintf(lines[3], sizeof lines[3], "LOW BAT");
    else snprintf(lines[3], sizeof lines[3], "BMP %-5s GNSS %s", baro, gps);
  }
  panel.show(text);
}

// Leave room for a bounded panel operation before the next IMU sample.
// Allow the panel to report faults even when fresh IMU samples stop arriving.
bool panelHasBusWindow(uint32_t now, uint32_t budgetUs) {
  if (sleepPending || !acquisition.isImuReady() || now - imuHealth.lastSampleMs >= kMinimumSampleTimeoutMs) return true;
  if (!imuHealth.haveSample) return false;
  const uint32_t imuPeriod = 1000000UL / imuRateHz(settings);
  const uint32_t age = micros() - acquisition.lastImuSample().timestampUs;
  return age < imuPeriod && imuPeriod - age >= budgetUs;
}

void serviceActivityPanel() {
  if (rebootPending) return;
  const uint32_t now = millis();
  // Keep a service window at the fastest IMU rate on the fast bus.
  const bool fastImu = imuRateHz(settings) == 400 && settings.fastI2c && acquisition.isBusClockConfirmed();
  const uint32_t budgetUs = fastImu ?
                            ActivityPanel::kFastServiceBudgetUs : ActivityPanel::kStandardServiceBudgetUs;
  if (!panelHasBusWindow(now, budgetUs)) return;
  const bool sleepPrompt = buttonPressed && buttonRawPressed && !ignoreButtonRelease &&
                           now - buttonPressedMs >= kSleepHoldMs;
  if (panelServiceEnabled && oledEnabled && panel.hasDisplay() && (panelTextDirty || sleepPrompt != panelSleepPrompt ||
                             now - panelRefreshMs >= kPanelRefreshMs)) {
    refreshPanelText(now, sleepPrompt);
    panelSleepPrompt = sleepPrompt;
    panelRefreshMs = now;
    panelTextDirty = false;
    if (!panelHasBusWindow(now, budgetUs)) return;
  }
  const bool hadDisplay = panel.hasDisplay();
  panel.service(now, !sleepPending, useShortPanelTimeout(), !sleepPending, panelServiceEnabled);
  if (!hadDisplay && panel.hasDisplay()) {
    panelTextDirty = true;
    static bool recoveryLogged = false;
    static uint32_t lastRecoveryLogMs = 0;
    if (!recoveryLogged || now - lastRecoveryLogMs >= kOledRecoveryLogIntervalMs) {
      LOGI("OLED detected at 0x%02X.", Board::Panel::kOledAddress);
      recoveryLogged = true;
      lastRecoveryLogMs = now;
    }
  }

  static bool lowLogged = false;
  const auto &battery = panel.battery();
  if (battery.valid) {
    const bool low = battery.percent < kLowBatteryPercent;
    if (low && !lowLogged) LOGW("Low battery: %.0f%% (%.2f V).", battery.percent, battery.voltage);
    lowLogged = low;
  }
}

// Prepare the digital low level before returning GPIO10 from RTC hold to the
// normal GPIO controller. The board's EN pull-down also covers the handover.
void restoreAwakePins() {
  gpio_set_level(kRtcGnssEnable, 0);
  rtc_gpio_hold_dis(kRtcGnssEnable);
  rtc_gpio_deinit(kRtcGnssEnable);
  gnss.initializePowerOff();
  rtc_gpio_deinit(kRtcButton);
  pinMode(Board::kWakeButton, INPUT_PULLUP);
}

bool externalPowerPresent() {
  return Board::Power::kUsbSense >= 0 && digitalRead(Board::Power::kUsbSense) == HIGH;
}

bool batteryStartupAllowed() {
  if (externalPowerPresent()) return true;
  if (panel.hasGauge()) delay(kBatteryStartupSampleMs);
  float voltage = 0;
  const bool valid = panel.readBatteryVoltage(voltage);
  if (externalPowerPresent()) return true;
  if (lowBatteryWakeLock) return valid && voltage >= Board::Power::kRestartVoltage;
  return !valid || voltage > Board::Power::kShutdownVoltage;
}

void requestSleep(bool forLowBattery) {
  if (bleShutdownIncomplete && !forLowBattery) {
    lastSleepCancellation = "BLE host shutdown incomplete. Use x over USB.";
    LOGE("%s", lastSleepCancellation);
    return;
  }
  gnssBeforeSleep = gnss.requestedOn();
  if (!gnss.requestPower(false)) {
    LOGE("GNSS shutdown request failed.");
    if (!forLowBattery) {
      lastSleepCancellation = "GNSS shutdown request failed.";
      return;
    }
  }
  if (forLowBattery) {
    pendingProfileRollback.reset();
    bleRestoreTarget.reset();
    rebootPending = false;
  }
  lowBatterySleep = forLowBattery;
  sleepPending = true;
  panelTextDirty = true;
  sleepRequestedMs = millis();
  reportingBeforeSleep = dataReporting;
  dataReporting = false;
  if (!batteryStartupBlocked) scheduleBleChange(CommandSource::Usb);
  if (forLowBattery) LOGW("Low battery shutdown. Connect USB to charge.");
  else LOGI("Entering deep sleep. Press D12 to wake.");
}

void serviceBatteryProtection() {
  if (sleepPending || rebootPending) return;
  const auto &battery = panel.battery();
  const uint32_t sampleMs = panel.batterySampleMs();
  if (externalPowerPresent()) {
    batteryLowTracking = false;
    waitingForBatteryPoweredSample = true;
    batteryLowLastMs = sampleMs;
    return;
  }
  if (waitingForBatteryPoweredSample && sampleMs == batteryLowLastMs) return;
  waitingForBatteryPoweredSample = false;
  if (!battery.valid || millis() - sampleMs > kBatterySampleMaxAgeMs || battery.voltage > Board::Power::kShutdownVoltage) {
    batteryLowTracking = false;
    return;
  }
  if (!batteryLowTracking || sampleMs - batteryLowLastMs > kBatterySampleMaxAgeMs) {
    batteryLowSinceMs = sampleMs;
    batteryLowTracking = true;
  }
  batteryLowLastMs = sampleMs;
  if (sampleMs - batteryLowSinceMs >= kBatteryLowConfirmMs) {
    // Recheck at the operating load, before shutting down the radio or GNSS.
    float voltage = 0;
    if (panel.readBatteryVoltage(voltage) && voltage <= Board::Power::kShutdownVoltage && !externalPowerPresent()) {
      requestSleep(true);
    } else {
      batteryLowTracking = false;
    }
  }
}

// Debounce both transitions and measure the hold between those edges. Ignore
// the first release when D12 was already held at boot or through wakeup.
void serviceSleepButton() {
  const uint32_t now = millis();
  const bool pressed = digitalRead(Board::kWakeButton) == LOW;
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
  } else if (!sleepPending && !rebootPending) {
    panelTextDirty = true;
    if (buttonChangedMs - buttonPressedMs >= kSleepHoldMs) requestSleep(false);
    else panelPage = static_cast<PanelPage>((static_cast<unsigned>(panelPage) + 1) %
                                           static_cast<unsigned>(PanelPage::Count));
  }
}

// D12 wakes on a low level. D10 stays actively low under RTC hold regardless
// of the state of the digital GPIO controller during deep sleep.
bool armDeepSleepPins(bool wakeOnRelease) {
  return rtc_gpio_init(kRtcButton) == ESP_OK &&
         rtc_gpio_set_direction(kRtcButton, RTC_GPIO_MODE_INPUT_ONLY) == ESP_OK &&
         rtc_gpio_pullup_en(kRtcButton) == ESP_OK &&
         rtc_gpio_pulldown_dis(kRtcButton) == ESP_OK &&
         esp_sleep_enable_ext0_wakeup(kRtcButton, wakeOnRelease ? 1 : 0) == ESP_OK &&
         rtc_gpio_init(kRtcGnssEnable) == ESP_OK &&
         rtc_gpio_set_level(kRtcGnssEnable, 0) == ESP_OK &&
         rtc_gpio_set_direction(kRtcGnssEnable, RTC_GPIO_MODE_OUTPUT_ONLY) == ESP_OK &&
         rtc_gpio_hold_en(kRtcGnssEnable) == ESP_OK;
}

constexpr auto kRtcStemmaPower = static_cast<gpio_num_t>(PIN_I2C_POWER);
constexpr auto kRtcPixelPower = static_cast<gpio_num_t>(NEOPIXEL_POWER);
constexpr auto kRtcSda = static_cast<gpio_num_t>(Board::I2c::kSda);
constexpr auto kRtcScl = static_cast<gpio_num_t>(Board::I2c::kScl);

bool holdRailOff(gpio_num_t pin) {
  return rtc_gpio_init(pin) == ESP_OK && rtc_gpio_set_level(pin, 0) == ESP_OK &&
         rtc_gpio_set_direction(pin, RTC_GPIO_MODE_OUTPUT_ONLY) == ESP_OK &&
         rtc_gpio_hold_en(pin) == ESP_OK;
}

void restoreDigitalPin(gpio_num_t pin) {
  rtc_gpio_hold_dis(pin);
  rtc_gpio_deinit(pin);
}

void restoreFeatherRails() {
  gpio_set_level(kRtcStemmaPower, 1);
  gpio_set_level(kRtcPixelPower, 1);
  restoreDigitalPin(kRtcStemmaPower);
  restoreDigitalPin(kRtcPixelPower);
  pinMode(PIN_I2C_POWER, OUTPUT);
  digitalWrite(PIN_I2C_POWER, HIGH);
  pinMode(NEOPIXEL_POWER, OUTPUT);
  digitalWrite(NEOPIXEL_POWER, HIGH);
  delay(20);
  restoreDigitalPin(kRtcSda);
  restoreDigitalPin(kRtcScl);
}

void cancelSleep(const char *message) {
  lastSleepCancellation = message;
  sleepPending = false;
  lowBatterySleep = false;
  batteryLowTracking = false;
  bleChange = BleChange::Idle;
  panelTextDirty = true;
  dataReporting = reportingBeforeSleep;
  if (gnssBeforeSleep && !gnss.requestPower(true)) LOGE("GNSS could not resume after canceled sleep.");
  if (sleepPeripheralsPrepared) {
    sleepPeripheralsPrepared = false;
    if (acquisition.startBus(Wire)) {
      panel.beginBattery();
      panel.beginDisplay(i2cClockHz(settings));
    } else {
      LOGE("Could not restore I2C after canceled sleep.");
    }
    commandReply.clear();
    applyLocalMeasurement(commandReply, true);
    commandReply.enqueue(usbOutput);
  }
  if (settings.links.bleEnabled && !bleOn && !bleShutdownIncomplete) scheduleBleChange(CommandSource::Usb);
  LOGE("Sleep cancelled. %s", message);
}

void serviceSleepShutdown() {
  if (!sleepPending) return;
  const uint32_t elapsed = millis() - sleepRequestedMs;
  if (lowBatterySleep && externalPowerPresent()) {
    if (batteryStartupBlocked) ESP.restart();
    cancelSleep("External power detected.");
    return;
  }
  if (!gnss.powerIsOff()) {
    if (elapsed < kGnssSleepTimeoutMs) return;
    if (!lowBatterySleep) {
      cancelSleep("GNSS shutdown timed out.");
      return;
    }
  }
  const bool transportsBusy = bleOn || bleChange != BleChange::Idle;
  if (elapsed < kSleepNoticeMs || (transportsBusy && (!lowBatterySleep || elapsed < kGnssSleepTimeoutMs)) ||
      (!lowBatterySleep && (buttonPressed || buttonRawPressed))) return;

  if (!sleepPeripheralsPrepared) {
    lastPeripheralSleep = {};
    lastPeripheralSleep.attempted = true;
    lastPeripheralSleep.gnssTimedOut = !gnss.powerIsOff();
    lastPeripheralSleep.bleTimedOut = transportsBusy;
    if (lowBatterySleep && !batteryStartupBlocked) {
      if (!gnss.powerIsOff()) LOGW("GNSS shutdown timed out. Holding D10 low in sleep.");
      if (transportsBusy) LOGW("BLE shutdown timed out. Entering deep sleep.");
    }
    const uint16_t previousTimeout = Wire.getTimeOut();
    Wire.setTimeOut(kI2cDiagnosticTimeoutMs);
    const auto status = acquisition.prepareForDeepSleep(Wire);
    lastPeripheralSleep.sensors = status;
    Wire.setTimeOut(previousTimeout);
    if (status.imu != BMI3_OK) LOGW("BMI323 suspend failed (status %d).", status.imu);
    if (status.magnetometer != BMM350_OK) LOGW("BMM350 suspend failed (status %d).", status.magnetometer);
    if (status.barometer != BMP5_OK) LOGW("BMP581 deep standby failed (status %d).", status.barometer);
    lastPeripheralSleep.gaugeFailed = !panel.setBatterySleep(true);
    if (lastPeripheralSleep.gaugeFailed) LOGW("MAX17048 sleep failed.");
    lastPeripheralSleep.oledFailed = !panel.prepareDisplaySleep();
    if (lastPeripheralSleep.oledFailed) {
      lastPeripheralSleep.oledError = panel.displayFailure().detail;
      LOGW("SSD1306 display and charge pump shutdown failed (%d).", lastPeripheralSleep.oledError);
    }
    fusionReady = false;
    fusionMoving = false;
    sleepPeripheralsPrepared = true;
    return; // Give the foreground a pass to drain shutdown diagnostics.
  }

  // Low voltage must not leave the brick running with a stuck button. In that
  // case wait in deep sleep for release, then run the voltage check again.
  const bool wakeOnRelease = lowBatterySleep && digitalRead(Board::kWakeButton) == LOW;
  const bool armed = armDeepSleepPins(wakeOnRelease);
  const bool wakeAsserted = armed && rtc_gpio_get_level(kRtcButton) == (wakeOnRelease ? 1 : 0);
  // This only returns if sleep is rejected.
  if (armed && !wakeAsserted) {
    panel.resetBusState();
    const bool busStopped = acquisition.stopBus(Wire);
    const bool busReleased = busStopped && rtc_gpio_isolate(kRtcSda) == ESP_OK &&
                             rtc_gpio_isolate(kRtcScl) == ESP_OK;
    lastPeripheralSleep.busReleaseFailed = !busReleased;
    const bool stemmaOff = busReleased && holdRailOff(kRtcStemmaPower);
    const bool pixelOff = holdRailOff(kRtcPixelPower);
    lastPeripheralSleep.railHoldFailed = (busReleased && !stemmaOff) || !pixelOff;
    if (rtc_gpio_get_level(kRtcButton) != (wakeOnRelease ? 1 : 0)) {
      if (lowBatterySleep) lowBatteryWakeLock = true;
      esp_deep_sleep_try_to_start();
    }
    restoreFeatherRails();
  }
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
  restoreAwakePins();
  if (!lowBatterySleep) cancelSleep("Could not enter deep sleep.");
}

// Give the operator time to open USB Serial before sensor initialization.
// Drain the prompt while waiting so it can reach a terminal that opens late.
void serialTrigger(uint32_t seconds) {
  if (seconds == 0) return;
  commandReply.clear();
  replyLine(commandReply, LOG_LEVEL_INFO, "Press Enter to continue or wait %lu seconds.",
            static_cast<unsigned long>(seconds));
  commandReply.enqueue(usbOutput);
  const size_t promptBytes = usbOutput.available();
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
  if (usbOutput.available() == promptBytes) usbOutput.clear();
}

// Start sensors immediately by default and retain the setup result for late USB or BLE clients.
void setup() {
  acquisition.initializeDataReadyWake();
  restoreAwakePins();
  if constexpr (Board::Power::kUsbSense >= 0) pinMode(Board::Power::kUsbSense, INPUT);
  buttonRawPressed = buttonPressed = digitalRead(Board::kWakeButton) == LOW;
  ignoreButtonRelease = buttonPressed;
  buttonChangedMs = millis();

  Settings saved;
  const SettingsRead status = readSettings(saved);
  Serial.begin(status == SettingsRead::Loaded ? saved.hostSerialBaud : settings.hostSerialBaud);
  logSetOutput(firmwareDiagnostics);
  logSetLevel(status == SettingsRead::Loaded ? saved.links.logLevel : settings.links.logLevel);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  restoreFeatherRails();
  // Read the gauge before a saved profile can start high-current loads.
  const uint32_t bootClockHz = i2cClockHz(status == SettingsRead::Loaded ? saved : settings);
  acquisition.setBusClock(Wire, bootClockHz);
  if (acquisition.startBus(Wire)) panel.beginBattery();
  if (!batteryStartupAllowed()) {
    batteryStartupBlocked = true;
    requestSleep(true);
    return;
  }
  lowBatteryWakeLock = false;
  serialTrigger(kSerialTriggerSeconds);
  commandReply.clear();
  replyLine(commandReply, LOG_LEVEL_INFO, "MediBrick Activity v2 firmware. Send ? for help.");
  bootReport.wokeFromButton = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0;
  if (bootReport.wokeFromButton) {
    replyLine(commandReply, LOG_LEVEL_INFO, "Woke from D12.");
  }
  commandReply.enqueue(usbOutput);
  commandReply.clear();
  if (status == SettingsRead::Loaded) {
    const bool applied = applyProfile(saved, commandReply, CommandSource::Usb, true);
    bootReport.profileSource = "saved profile";
    logSetLevel(settings.links.logLevel);
    if (applied) LOGI("Loaded saved settings.");
  } else {
    if (status == SettingsRead::Invalid) {
      bootReport.profileSource = "defaults after invalid saved settings";
    }
    measurementRunning = settings.autostart && modeHasMotionSensors(settings.mode);
    applyLocalMeasurement(commandReply, true);
    logSetLevel(settings.links.logLevel);
  }
  // Use the final bus clock in case the saved profile fell back to defaults.
  if (acquisition.startBus(Wire)) {
    if (!panel.hasGauge()) panel.beginBattery();
    panel.beginDisplay(i2cClockHz(settings));
  }
  serviceBleChange();
  bootReport.profile = settings;
  bootReport.gnssRequested = gnss.requestedOn();
  if (settings.autostart && settings.gnssEnabled && !bootReport.gnssRequested)
    LOGE("GNSS startup request failed. Send G1 to retry.");
  bootReport.motionSetup = {acquisition.failedOperation(), acquisition.failedStatus()};
  bootReport.barometerSetup = {acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus()};
  bootReport.measurementRunning = measurementRunning;
  bootReport.fusionReady = fusionReady;
  bootReport.bleReady = bleOn;
  if (status == SettingsRead::Invalid) LOGW("Invalid saved settings. Using defaults.");
  if (bootReport.rejectedProfile.operation) {
    LOGW("Saved sensor profile rejected at %s (status %d).",
         bootReport.rejectedProfile.operation, bootReport.rejectedProfile.status);
  }
  if (measurementRunning && modeHasMotionSensors(settings.mode)) {
    if (bootReport.motionSetup.operation) {
      LOGE("Body sensors unavailable at %s (status %d).", bootReport.motionSetup.operation, bootReport.motionSetup.status);
    } else if (modeRunsFusion(settings.mode) && !fusionReady) {
      LOGE("Fusion initialization failed.");
    }
  }
  if (bootReport.barometerSetup.operation) {
    LOGW("BMP581 unavailable at %s (status %d).",
         bootReport.barometerSetup.operation, bootReport.barometerSetup.status);
  }
  if (logGetLevel() <= LOG_LEVEL_INFO) {
    commandReply.clear();
    printBootReport(commandReply);
    commandReply.enqueue(usbOutput);
  }
  serviceSensorDiagnostics();
  serviceActivityPanel();
}

// Service sensors first. Each link drains independently of the other.
void loop() {
  refreshUsbSession();
  if (batteryStartupBlocked) {
    firmwareDiagnostics.drain();
    drainUsbOutput();
    serviceSleepShutdown();
    vTaskDelay(1);
    return;
  }
  const bool sensorWaitActive = acquisitionWaitRequested() && acquisitionWaitEligible();
  acquisition.setDataReadyWakeEnabled(sensorWaitActive);
  // Edges already signaled here are visible to the upcoming sensor reads. An
  // edge arriving after those reads still leaves a signal for the next pass.
  if (sensorWaitActive) acquisition.waitForDataReady(0);
  serviceSleepButton();
  refreshBleSession();
  const uint32_t imuStartUs = micros();
  const bool paired = acquisition.service();
  const uint32_t imuElapsedUs = micros() - imuStartUs;
  if (paired) calibrationCapture.record(acquisition);
  const bool fusionUpdated = paired && fusionReady && updateFusion();
  const uint32_t barometerStartUs = micros();
  acquisition.serviceBarometer();
  const uint32_t acquisitionUs = imuElapsedUs + (micros() - barometerStartUs);
  if (acquisitionUs > maxAcquisitionUs) maxAcquisitionUs = acquisitionUs;
  serviceSensorDiagnostics();
  if (!sleepPeripheralsPrepared) serviceActivityPanel();
  serviceBatteryProtection();
  if (paired && (!modeRunsFusion(settings.mode) || fusionUpdated)) {
    ++eligibleSensorRows;
    uint8_t links = reportingLinks();
    if ((links & kDataUsb) && eligibleSensorRows % settings.links.usbDecimation != 0) links &= ~kDataUsb;
    if ((links & kDataBle) && eligibleSensorRows % settings.bleDecimation != 0) links &= ~kDataBle;
    if (links) queueSensorOutput(links);
  }
  serviceGnssOutput();
  if (!rebootPending && !sleepPending && !pendingProfileRollback && !bleRestoreTarget &&
      usbSessionActive && !calibrationCapture.exporting()) {
    serviceCommands(Serial, usbReader, usbOutput, CommandSource::Usb);
  }
  if (!rebootPending && !sleepPending && bleChange == BleChange::Idle && bleSessionReady()) {
    serviceCommands(ble, bleReader, bleOutput, CommandSource::Ble);
  }
  const bool measuring = measurementRunning || gnss.requestedOn();
  if (!rebootPending && !sleepPending) serviceCalibrationCapture();
  if (!calibrationCapture.exporting()) {
    firmwareDiagnostics.drain();
    bleDiagnostics.drain();
  }
  drainUsbOutput();
  drainBleOutput();
  checkBleProgress();
  serviceBleChange();
  serviceSleepShutdown();
  sampleSystemResources();
  if (rebootPending && !bleOn && bleChange == BleChange::Idle) {
    const uint32_t elapsed = millis() - rebootRequestedMs;
    if (elapsed >= 250 && gnss.powerIsOff()) ESP.restart();
    if (elapsed >= kGnssSleepTimeoutMs) {
      cancelBleChange("Reboot canceled. GNSS shutdown timed out.");
      if (settings.links.bleEnabled) startBle();
    }
  }
  // GNSS UART service runs in its own task. The foreground can wait for a
  // tick when there is no local acquisition and the links have no traffic.
  const bool idleMode = !measuring;
  const bool gnssOnlyMode = settings.mode == MeasurementMode::Gnss &&
                            !acquisition.isReady() && !acquisition.isBarometerReady();
  if ((idleMode || gnssOnlyMode) && !rebootPending && !sleepPending && !calibrationCapture.exporting() &&
      (!Serial || (usbOutput.available() == 0 && Serial.available() == 0)) &&
      (!bleSubscribed || (bleOutput.available() == 0 && ble.available() == 0))) {
    vTaskDelay(1);
  }
  if (sensorWaitActive && acquisitionWaitRequested() && acquisitionWaitEligible() &&
      !rebootPending && !sleepPending && !calibrationCapture.exporting() && !acquisition.hasPendingRead() &&
      (!Serial || (usbOutput.available() == 0 && Serial.available() == 0)) &&
      (!bleSubscribed || (bleOutput.available() == 0 && ble.available() == 0))) {
    if (acquisition.waitForDataReady(kAcquisitionWaitTicks)) ++acquisitionSensorWakes;
    else ++acquisitionTimeoutWakes;
  }
}
