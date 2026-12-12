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
#include <cfloat>
#include <cmath>
#include <cstring>

#include "../ActivityBrickV2Board.h"
#include "ActivityPanel.h"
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
constexpr double kStandardSeaLevelMbar = 1013.25;

constexpr uint32_t kMaxMagAgePeriods = 2; // Accept magnetic readings up to two BMM350 periods old.
constexpr uint32_t kMaxStillQuietMs = (UINT32_MAX / 2) / 1000; // Within half the microsecond counter range.

struct LinkSettings {
  uint8_t bleEnabled = 0;
  uint8_t bleMode = 3;
  int8_t blePower = kBlePowerAuto;
  uint8_t dataLinks = kDataUsb;
  uint8_t decimation = kDefaultSampleDecimation;
  uint8_t logLevel = LOG_LEVEL_INFO;
  char bleName[kBleNameMax + 1] = "MediBrickActivity";
};

enum class CommandSource { Usb, Ble };
enum class MeasurementMode : uint8_t { Off, Ahrs, AhrsBarometer, Gnss, All, Fusion, FusionBarometer, FusionAll };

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

// Persist one versioned record for sensor, link, and measurement settings.
struct Settings {
  uint8_t version = 11;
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
  MeasurementMode mode = MeasurementMode::AhrsBarometer;
  uint8_t autostart = 1;
  uint8_t fastI2c = 0;
  uint8_t gnssRateHz = GnssBoard::MaxM10s::kNavigationHz;
  uint8_t reserved = 0; // Preserve the flash record layout.
  uint32_t hostSerialBaud = kDefaultSerialBaud;
  FusionSettings fusion{};
  StillnessSettings stillness{};
  float gravityMps2 = UUtzinger_Motion::kStandardGravity;
  CalibrationSite calibrationSite{};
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
              offsetof(Settings, hostSerialBaud) == 48 &&
              offsetof(Settings, fusion) == kV4SettingsBytes &&
              offsetof(FusionSettings, calibration) == 4 &&
              offsetof(Settings, stillness) == kV6ToV8SettingsBytes &&
              offsetof(Settings, gravityMps2) == kV9SettingsBytes &&
              offsetof(Settings, calibrationSite) == kV10SettingsBytes && sizeof(Settings) == 232 &&
              offsetof(LegacyV5Fusion, accel) == 4 && sizeof(LegacyV5Fusion) == kV5SettingsBytes - kV4SettingsBytes,
              "Update the NVS schema when the settings layout changes.");

enum class SettingsRead { Loaded, Missing, Invalid };

const char *measurementModeName(MeasurementMode mode);
const char *measurementModeName(MeasurementMode mode) {
  static constexpr const char *names[] = {"Off", "AHRS", "AHRS + Barometer", "GNSS", "AHRS + Barometer + GNSS",
                                         "Fusion", "Fusion + Barometer", "Fusion + Barometer + GNSS"};
  return names[static_cast<uint8_t>(mode)];
}

bool modeUsesFusionOutput(MeasurementMode mode);
bool modeUsesFusionOutput(MeasurementMode mode) {
  return mode >= MeasurementMode::Fusion;
}

bool modeHasAhrs(MeasurementMode mode);
bool modeHasAhrs(MeasurementMode mode) {
  return mode == MeasurementMode::Ahrs || mode == MeasurementMode::AhrsBarometer ||
         mode == MeasurementMode::All || modeUsesFusionOutput(mode);
}

bool modeHasBarometer(MeasurementMode mode);
bool modeHasBarometer(MeasurementMode mode) {
  return mode == MeasurementMode::AhrsBarometer || mode == MeasurementMode::All ||
         mode == MeasurementMode::FusionBarometer || mode == MeasurementMode::FusionAll;
}

bool modeHasGnss(MeasurementMode mode);
bool modeHasGnss(MeasurementMode mode) {
  return mode == MeasurementMode::Gnss || mode == MeasurementMode::All || mode == MeasurementMode::FusionAll;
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

bool validBleName(const char *name) {
  const size_t length = strnlen(name, kBleNameMax + 1);
  if (length == 0 || length > kBleNameMax) return false;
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

// Keep both IMU channels active for paired Fusion input. Check the low-power
// averaging limit and reject BMM350 combinations Bosch would silently reduce.
bool validSettings(const Settings &s) {
  if (s.version != kDefaultSettings.version ||
      s.mode > MeasurementMode::FusionAll || s.autostart > 1 ||
      s.gnssRateHz < 1 || s.gnssRateHz > GnssReceiver::kMaxRateHz ||
      s.fastI2c > 1 || s.hostSerialBaud < kMinSerialBaud || s.hostSerialBaud > kMaxSerialBaud ||
      s.imuOdr < BMI3_ACC_ODR_25HZ || s.imuOdr > BMI3_ACC_ODR_400HZ ||
      s.accelRange > BMI3_ACC_RANGE_16G || s.gyroRange > BMI3_GYR_RANGE_2000DPS ||
      s.accelAverage > BMI3_ACC_AVG64 || s.gyroAverage > BMI3_GYR_AVG64 ||
      s.accelBandwidth > BMI3_ACC_BW_ODR_QUARTER || s.gyroBandwidth > BMI3_GYR_BW_ODR_QUARTER ||
      s.magOdr < BMM350_DATA_RATE_400HZ || s.magOdr > BMM350_DATA_RATE_1_5625HZ ||
      s.magAverage > BMM350_AVERAGING_8 ||
      s.links.bleEnabled > 1 || s.links.bleMode > 3 ||
      (s.links.blePower != kBlePowerAuto && (s.links.blePower < kBlePowerMin || s.links.blePower > kBlePowerMax)) ||
      (s.links.dataLinks & ~kDataAll) != 0 || s.links.decimation == 0 || s.links.logLevel > LOG_LEVEL_NONE ||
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
      length != kV6ToV8SettingsBytes && length != kV9SettingsBytes && length != kV10SettingsBytes) {
    return SettingsRead::Invalid;
  }
  const uint8_t recordVersion = length == kV1SettingsBytes ? 1 : length == kV2SettingsBytes ? 2 :
                                length == kV3SettingsBytes ? 3 : length == kV4SettingsBytes ? 4 :
                                length == kV5SettingsBytes ? 5 : length == kV9SettingsBytes ? 9 :
                                length == kV10SettingsBytes ? 10 :
                                kDefaultSettings.version;
  if (recordVersion == 5) {
    uint8_t bytes[kV5SettingsBytes];
    if (prefs.getBytes(kSettingsKey, bytes, length) != length) return SettingsRead::Invalid;
    std::memcpy(reinterpret_cast<uint8_t *>(&stored), bytes, kV4SettingsBytes);
    LegacyV5Fusion legacy;
    std::memcpy(&legacy, bytes + kV4SettingsBytes, sizeof(legacy));
    stored.fusion.useMagnetometer = legacy.useMagnetometer;
    stored.fusion.useCalibration = legacy.useCalibration;
    auto &calibration = stored.fusion.calibration;
    calibration.accelCalibration = {legacy.accel.offset, legacy.accel.sensitivity};
    calibration.gyroCalibration = {legacy.gyro.offset, legacy.gyro.sensitivity};
    calibration.magCalibration.hardIron = legacy.mag.offset;
    calibration.magCalibration.sensitivity = legacy.mag.sensitivity;
    // V5 Fmm was the native magnetic correction. Keep it as soft iron.
    calibration.magCalibration.softIron = legacy.mag.matrix;
  } else if (prefs.getBytes(kSettingsKey, &stored, length) != length) {
    return SettingsRead::Invalid;
  }
  if (length == kV6ToV8SettingsBytes) {
    if (stored.version < 6 || stored.version > 8) return SettingsRead::Invalid;
    if (stored.version == 6) {
      if (stored.mode > MeasurementMode::All) return SettingsRead::Invalid;
      stored.fusion.motionOutput = kDefaultSettings.fusion.motionOutput;
    }
  } else if (stored.version != recordVersion) {
    return SettingsRead::Invalid;
  }
  if (stored.version < 8) stored.gnssRateHz = kDefaultSettings.gnssRateHz;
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

// Owns I2C initialization and sensor reads in the foreground loop.
SensorAcquisition acquisition;
ActivityPanel panel(Wire);
CalibrationCapture calibrationCapture;
bool panelTextDirty = true;
Settings settings = kDefaultSettings;
uint8_t panelTimeoutOverrideMs = 0; // Default until explicitly overridden for a bench comparison.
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

struct BootReport {
  Settings profile{};
  const char *profileSource = "defaults";
  SetupFailure rejectedProfile{};
  SetupFailure motionSetup{};
  SetupFailure barometerSetup{};
  bool wokeFromButton = false;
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

// Fixed-width Stethoscope-style help. The bordered menu is sent as one
// queued USB reply, even when CSV telemetry is enabled.
constexpr char kFirmwareVersion[] = "v0.1.0";
constexpr char kHelpBorder[] = "===================================================================================";
constexpr char kHelpRows[][sizeof(kHelpBorder)] = {
    "| GENERAL COMMANDS                       | DATA AND START/STOP                    |",
    "|----------------------------------------|----------------------------------------|",
    "| ?: help screen                         | z: toggle data reporting on/off        |",
    "| s: show current settings               | z[s|b|a]: USB, BLE, both, off          |",
    "| i: show system info and limits         | z[S|B|A]: USB, BLE, both, on           |",
    "| x: reboot                              | .: toggle measurement                  |",
    "| D12: hold 2 s, release to sleep        | >: start measurement                   |",
    "| D12: tap for screen, press to wake     | <: stop measurement                    |",
    "|                                        | A<0|1>: autostart at boot              |",
    "|========================================|========================================|",
    "| PERSISTENCE                            | MEASUREMENT MODES                      |",
    "|----------------------------------------|----------------------------------------|",
    "| Ps: save NVS settings                  | m0: acquisition off                    |",
    "| Pl: load NVS settings                  | m1: AHRS, m2: AHRS + Barometer         |",
    "| Pd: print NVS settings                 | m3: GNSS, m4: AHRS + Barometer + GNSS  |",
    "| Pc: clear NVS settings                 | m5: Fusion, m6: Fusion + Barometer     |",
    "| Pr, Pr1: default configuration         | m7: Fusion + Barometer + GNSS          |",
    "|========================================|========================================|",
    "| ENGINEERING: BMI323 IMU                | ENGINEERING: BMM350 MAGNETOMETER       |",
    "|----------------------------------------|----------------------------------------|",
    "| I: show accel and gyro XYZ + norm      | M: show magnetic XYZ + norm in uT      |",
    "| R / Ir<Hz>: 25/50/100/200/400 Hz       | Mr<Hz>,<avg>: rate and averaging       |",
    "| Ia<g>,<avg>,<mode>,<bw>: accel         | 1.5625 to 400 Hz in powers of two      |",
    "| Ig<dps>,<avg>,<mode>,<bw>: gyro        | avg: 1, 2, 4, 8                        |",
    "| g: 2/4/8/16  dps:125/250/500/1000/2000 | 400/200/100/<=50 Hz: max avg 1/2/4/8   |",
    "| avg: 1/2/4/8/16/32/64  bw: ODR/(2|4)   |                                        |",
    "| mode: 3 low, 4 normal, 7 high          |                                        |",
    "| low mode: rate x avg < 6400            |                                        |",
    "|========================================|========================================|",
    "| ENGINEERING: BMP581 BAROMETER          | ENGINEERING: MAX-M10S GNSS             |",
    "|----------------------------------------|----------------------------------------|",
    "| Q: show pressure, altitude, temp       | G: show latest GNSS CSV record         |",
    "| Qz: zero pressure and altitude         | Gs: power, fix, data age, sample rate  |",
    "| Qa: return to absolute readings        | G1 / G0: power on / off (boot off)     |",
    "| Qp<mbar>: set sea-level reference      | Gr<1-3>: NAV-PVT Hz (default 1)        |",
    "|========================================|========================================|",
    "| ENGINEERING: FUSION (acc,gyr,[mag])                                             |",
    "|----------------------------------------|----------------------------------------|",
    "| F: Euler + residual NED acceleration   | Fs: show Fusion settings               |",
    "| Fm / FM: magnetic feedback off / on    | Fao/Fas<x,y,z>: accel offset, scale    |",
    "| Fc / FC: calibration off / on          | Fgo/Fgs<x,y,z>: gyro offset, scale     |",
    "| Fmr<3x3>: mag alignment rotation       | Fmo/Fms<x,y,z>: mag offset, scale      |",
    "| Fgr<m/s^2>: local gravity reference    | Fmm<3x3>: soft iron                    |",
    "|========================================|========================================|",
    "| ENGINEERING: MOTION (detects stillness, attempts velocity and postion)          |",
    "|----------------------------------------|----------------------------------------|",
    "| T: show pose and motion state          | NED accel, gyro, velocity, position    |",
    "| T0 / T1: motion output off / on        | Adds motion fields to AHRS or Fusion   |",
    "| Tz: zero velocity and position         | Uses the current orientation           |",
    "| Ts<g>,<deg/s>,<ms>: stillness          | Ts: show thresholds                    |",
    "|========================================|========================================|",
    "| ENGINEERING: CALIBRATION  (uses WMM2025 for mag and WGS-84 for gravity)         |",
    "|----------------------------------------|----------------------------------------|",
    "| C1: capture accel/mag for 2 minutes    | C: capture status, C0: discard RAM     |",
    "| Cl[<lat>,<lon>[,<h>[,<year>]]]         | Cl: show site, Cl0 clears it           |",
    "| Ce: export calibration CSV over USB    | Cw: retry saving RAM capture           |",
    "|========================================|========================================|",
    "| ENGINEERING: LINKS AND LOG             | ENGINEERING: BLUETOOTH SERIAL          |",
    "|----------------------------------------|----------------------------------------|",
    "| zS / zs: USB telemetry on / off        | Lb / LB: BLE stop / start              |",
    "| s: show nominal USB row rate           | Ln<name>: BLE name                     |",
    "| La<n>: output decimation               | Lm<0-3>: BLE link mode                 |",
    "| Ls<baud>: host UART rate at boot       | Lt<dBm> / Lta: BLE power / auto        |",
    "| l<0-5>: log level, debug to none       | Lbs: BLE library status                |",
    "| Li / LI: I2C 100 / 400 kHz             | Lm0 Fast, Lm1 LowPower,                |",
    "| Lw<0-2>: panel timeout default/1/2 ms  | Lm2 LongRange, Lm3 Balanced            |",
    "===================================================================================",
    "| Save settings with Ps to restore them at boot.                                  |",
};

// Include the title, its two borders, and CRLF on each line.
constexpr size_t kUsbReplyBytes = (sizeof(kHelpRows) / sizeof(kHelpRows[0]) + 3) * (sizeof(kHelpBorder) + 1);
constexpr size_t kUsbQueueBytes = 8192;
constexpr size_t kUsbRowBytes = 512;
constexpr size_t kGnssRowBytes = 256;
static_assert(kUsbReplyBytes + kUsbRowBytes <= kUsbQueueBytes, "USB queue must fit help and a telemetry row.");
constexpr size_t kUsbWriteBytesPerPass = 256;
using OutputQueue = RingBuffer<char, kUsbQueueBytes>;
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
uint32_t bleGnssDropped = 0;
uint32_t bleStallRestarts = 0;
uint32_t usbRowsDropped = 0;
uint32_t usbGnssDropped = 0;

constexpr char kUsbCsvHeader[] =
    "# time_us,a_mag_g,ax_g,ay_g,az_g,g_mag_dps,gx_dps,gy_dps,gz_dps,mag_time_us,m_mag_ut,mx_ut,my_ut,mz_ut,"
    "mag_present,roll_deg,pitch_deg,yaw_deg,moving,startup,mag_used,a_ned_mag_mps2,an_mps2,ae_mps2,ad_mps2";
constexpr char kFusionCsvHeader[] =
    "# time_us,roll_deg,pitch_deg,yaw_deg,moving,startup,mag_used,a_ned_mag_mps2,an_mps2,ae_mps2,ad_mps2,"
    "g_ned_mag_dps,gn_dps,ge_dps,gd_dps";
constexpr char kBarometerCsvFields[] =
    ",baro_time_us,baro_present,pressure_abs_mbar,pressure_mbar,altitude_m,baro_temp_c,baro_zeroed";
constexpr char kMotionCsvFields[] = ",vn_mps,ve_mps,vd_mps,pn_m,pe_m,pd_m";
constexpr char kUsbGnssHeader[] =
    "# GNSS_FIELDS,rx_us,fix_valid,fix_type,satellites,utc,lat_deg,lon_deg,msl_m,speed_mps,"
    "vel_mag_mps,vel_n_mps,vel_e_mps,vel_d_mps,hacc_m,vacc_m,sacc_mps";

bool usbDataEnabled() {
  return !calibrationCapture.exporting() && dataReporting && (settings.links.dataLinks & kDataUsb);
}

bool bleDataEnabled() {
  return dataReporting && (settings.links.dataLinks & kDataBle) && bleSubscribed && !bleChangePending;
}

size_t outputRoom(const OutputQueue &queue);
size_t outputRoom(const OutputQueue &queue) {
  return queue.capacity() - queue.available();
}

// Reserve space for a reply on each link and drop complete records separately.
void queueTelemetry(const char *row, size_t bufferSize, int length, uint32_t &usbDropped, uint32_t &bleDropped) {
  const size_t bytes = length > 0 ? static_cast<size_t>(length) : 0;
  if (usbDataEnabled() && usbHeaderSent) {
    if (bytes == 0 || bytes >= bufferSize || outputRoom(usbOutput) < kUsbReplyBytes + bytes) {
      ++usbDropped;
    } else {
      usbOutput.push(row, bytes);
    }
  }
  if (bleDataEnabled() && bleHeaderSent) {
    if (bytes == 0 || bytes >= bufferSize || outputRoom(bleOutput) < kUsbReplyBytes + bytes) {
      ++bleDropped;
    } else {
      bleOutput.push(row, bytes);
    }
  }
}

// Send the column names once when each link begins reporting or reconnects.
void serviceHeaders(OutputQueue &queue, bool enabled, bool &sent);
void serviceHeaders(OutputQueue &queue, bool enabled, bool &sent) {
  if (!enabled) {
    sent = false;
    return;
  }
  if (sent) return;
  const bool compact = modeUsesFusionOutput(settings.mode);
  const char *sensorHeader = compact ? kFusionCsvHeader : kUsbCsvHeader;
  const size_t sensorLength = strlen(sensorHeader);
  const size_t barometerLength = !compact || modeHasBarometer(settings.mode) ? sizeof(kBarometerCsvFields) - 1 : 0;
  const size_t motionLength = settings.fusion.motionOutput ? sizeof(kMotionCsvFields) - 1 : 0;
  const size_t gnssLength = sizeof(kUsbGnssHeader) - 1;
  if (outputRoom(queue) < kUsbReplyBytes + sensorLength + barometerLength +
                          motionLength + gnssLength + 2) return;
  queue.push(sensorHeader, sensorLength);
  if (barometerLength) queue.push(kBarometerCsvFields, barometerLength);
  if (motionLength) queue.push(kMotionCsvFields, motionLength);
  queue.push('\n');
  queue.push(kUsbGnssHeader, gnssLength);
  queue.push('\n');
  sent = true;
}

FusionVector gyroInNed(FusionVector bodyGyro) {
  const FusionQuaternion pose = fusion.quaternion();
  // Remove the scale error from Fusion's approximate quaternion normalisation.
  const FusionQuaternion unitPose = FusionQuaternionScale(pose, 1.0f / std::sqrt(FusionQuaternionNormSquared(pose)));
  return FusionMatrixMultiply(FusionQuaternionToMatrix(unitPose), bodyGyro);
}

// Queue one snapshot after Fusion updates. A full queue drops the entire newest row.
// The magnetometer columns carry the time-matched field, even if Fusion rejects it.
void queueSensorOutput(const UUtzinger_Fusion::MagneticSample *magnetic, bool moving) {
  const auto &sample = acquisition.lastImuSample();
  const auto angles = fusion.eulerDegrees().angle;
  const auto &motion = fusion.motion().state();
  const auto &linear = motion.earthAccelerationMps2;
  const bool magUsed = fusion.hasFreshMagnetometer() && !fusion.diagnostics().magnetometerIgnored;
  const bool compact = modeUsesFusionOutput(settings.mode);
  char row[kUsbRowBytes];
  int length = 0;
  const auto append = [&](const char *format, auto... values) {
    if (length < 0 || static_cast<size_t>(length) >= sizeof(row)) return;
    const int written = snprintf(row + length, sizeof(row) - length, format, values...);
    length = written < 0 ? -1 : length + written;
  };
  append("%lu", static_cast<unsigned long>(sample.timestampUs));
  if (!compact) {
    const auto &accel = sample.accelG.axis;
    const auto &gyro = sample.gyroDps.axis;
    const FusionVector field = magnetic ? magnetic->field : FUSION_VECTOR_ZERO;
    append(",%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f,%lu,%.3f,%.3f,%.3f,%.3f,%u",
           FusionVectorNorm(sample.accelG), accel.x, accel.y, accel.z,
           FusionVectorNorm(sample.gyroDps), gyro.x, gyro.y, gyro.z,
           magnetic ? static_cast<unsigned long>(magnetic->timestampUs) : 0UL,
           FusionVectorNorm(field), field.axis.x, field.axis.y, field.axis.z, static_cast<unsigned>(magnetic != nullptr));
  }
  append(",%.3f,%.3f,%.3f,%u,%u,%u", angles.roll, angles.pitch, angles.yaw,
         static_cast<unsigned>(moving), static_cast<unsigned>(fusion.flags().startup), static_cast<unsigned>(magUsed));
  append(",%.5f,%.5f,%.5f,%.5f", FusionVectorNorm(linear), linear.axis.x, linear.axis.y, linear.axis.z);
  if (compact) {
    const auto gyro = gyroInNed(sample.gyroDps);
    append(",%.3f,%.3f,%.3f,%.3f", FusionVectorNorm(gyro), gyro.axis.x, gyro.axis.y, gyro.axis.z);
  }
  if (!compact || modeHasBarometer(settings.mode)) {
    const auto *baro = acquisition.recentBarometer();
    const auto pressure = baro ? barometerReadout(baro->pressurePa) : BarometerReadout{};
    append(",%lu,%u,%.3f,%.3f,%.2f,%.2f,%u", baro ? static_cast<unsigned long>(baro->timestampUs) : 0UL,
           static_cast<unsigned>(baro != nullptr), pressure.absoluteMbar, pressure.pressureMbar,
           pressure.altitudeM, baro ? baro->temperatureC : 0.0, static_cast<unsigned>(zeroPressureMbar > 0));
  }
  if (settings.fusion.motionOutput) {
    const auto &velocity = motion.velocityMps.axis;
    const auto &position = motion.positionM.axis;
    append(",%.6g,%.6g,%.6g,%.6g,%.6g,%.6g", velocity.x, velocity.y, velocity.z, position.x, position.y, position.z);
  }
  append("%c", '\n');
  queueTelemetry(row, sizeof(row), length, usbRowsDropped, bleRowsDropped);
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
  const int prefix = snprintf(row, size, "# GNSS,%lu,%u,%u,%u,%s", static_cast<unsigned long>(status.receivedUs),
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
  if ((!usbDataEnabled() && !bleDataEnabled()) || !gnss.requestedOn()) return;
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
  queueTelemetry(row, sizeof(row), length, usbGnssDropped, bleGnssDropped);
}

// Restart acquisition and Fusion together so sample periods, magnetic age,
// and the Fusion gyro range always reflect the effective sensor settings.
bool startAhrs(const Settings &requested) {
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
  if (!acquisition.begin(Wire, calibration, sampling)) return false;

  UUtzinger_Fusion::Settings config;
  config.sampleRateHz = imuHz;
  config.gyroRangeDps = kGyroRanges[requested.gyroRange];
  config.maxMagAgeUs = sampling.maxMagAgeUs;
  fusionReady = fusion.begin(config) && fusion.motion().setLocalGravity(requested.gravityMps2);
  return fusionReady;
}

// Preserve the previous profile and try to restore acquisition if a hardware
// write or readback fails. None of these operations write to NVS.
bool applySettings(const Settings &requested, Print &output, SetupFailure *rejected = nullptr) {
  if (!validSettings(requested)) {
    output.println("# Invalid settings combination. Send ? for choices.");
    return false;
  }
  const uint32_t previousClock = i2cClockHz(settings);
  if (!acquisition.setBusClock(Wire, i2cClockHz(requested))) {
    if (rejected) *rejected = {"I2C clock change", 0};
    output.println("# I2C clock change failed. Send i for status.");
    return false;
  }
  if (measurementRunning && modeHasAhrs(requested.mode) && !startAhrs(requested)) {
    const char *operation = acquisition.isReady() ? "Fusion initialization" : acquisition.failedOperation();
    if (rejected) *rejected = {operation, acquisition.failedStatus()};
    output.printf("# Settings rejected at %s (status %d).\n", operation, acquisition.failedStatus());
    if (!acquisition.setBusClock(Wire, previousClock)) {
      settings.fastI2c = requested.fastI2c;
      output.println("# Previous I2C clock could not be restored. Send i for status.");
    }
    if (!startAhrs(settings)) {
      output.println("# Previous profile could not be restarted. Send i for status.");
    } else {
      output.println("# Previous settings restored.");
    }
    return false;
  }
  // A learned offset from the old gyro calibration is in a different frame or scale.
  const UUtzinger_InertialCalibration identity{};
  const auto &currentGyro = settings.fusion.useCalibration ? settings.fusion.calibration.gyroCalibration : identity;
  const auto &requestedGyro = requested.fusion.useCalibration ? requested.fusion.calibration.gyroCalibration : identity;
  if (std::memcmp(&currentGyro, &requestedGyro, sizeof(currentGyro)) != 0) fusion.resetGyroBias();
  settings = requested;
  return true;
}

// Apply the selected local acquisition state. GNSS has its own asynchronous worker.
bool applyLocalMeasurement(Print &output, bool startMissingAhrs) {
  const bool wantAhrs = measurementRunning && modeHasAhrs(settings.mode);
  const bool wantBarometer = measurementRunning && modeHasBarometer(settings.mode);
  if (!wantAhrs) {
    acquisition.stop();
    fusionReady = false;
  } else if (startMissingAhrs && !fusionReady && !startAhrs(settings)) {
    const char *operation = acquisition.isReady() ? "Fusion initialization" : acquisition.failedOperation();
    output.printf("# AHRS unavailable at %s (status %d). Send i for details.\n",
                  operation, acquisition.failedStatus());
  }

  if (wantBarometer && !acquisition.isBarometerReady()) {
    baroHealth = {};
    baroHealth.previous = baroCounts(acquisition.stats());
    acquisition.beginBarometer(Wire);
    if (!acquisition.isBarometerReady()) {
      output.printf("# BMP581 unavailable at %s (status %d). Send i for details.\n",
                    acquisition.failedBarometerOperation(), acquisition.barometerSetupStatus());
    }
  } else if (!wantBarometer && acquisition.isBarometerReady()) {
    acquisition.stopBarometer();
    if (const char *operation = acquisition.failedBarometerOperation()) {
      output.printf("# BMP581 failed to %s (status %d).\n", operation, acquisition.barometerSetupStatus());
    }
  }
  return (!wantAhrs || fusionReady) && (!wantBarometer || acquisition.isBarometerReady());
}

bool setMeasurementGnss(bool on, Print &output) {
  if (gnss.requestedOn() == on || gnss.requestPower(on)) return true;
  output.println(on ? "# Could not request GNSS power-on." : "# Could not request GNSS power-off.");
  return false;
}

// Flush new headers at the next measurement boundary without dropping queued replies.
void resetMeasurementHeaders() {
  usbHeaderSent = false;
  bleHeaderSent = false;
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
    char buffer[kUsbReplyBytes];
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
             (!health.warningSent || now - health.lastWarningMs >= kDiagnosticWarningIntervalMs)) {
    LOGW("%s %s, %lu missed, %lu read errors (last %d)", name, health.fault,
         static_cast<unsigned long>(counts.missed), static_cast<unsigned long>(counts.errors), lastError);
    health.warningSent = true;
    health.lastWarningMs = now;
  }
}

// Run diagnostics after acquisition so only the foreground reads these counters.
void serviceSensorDiagnostics() {
  const uint32_t now = millis();
  const auto &stats = acquisition.stats();
  if (measurementRunning && modeHasAhrs(settings.mode) && acquisition.isReady()) {
    checkSensorHealth(imuHealth, "BMI323", imuCounts(stats), stats.lastImuError,
                      1000000UL / imuRateHz(settings), now);
    checkSensorHealth(magHealth, "BMM350", magCounts(stats), stats.lastMagError, magPeriodUs(settings), now);
  }
  if (acquisition.isBarometerReady()) {
    checkSensorHealth(baroHealth, "BMP581", baroCounts(stats), stats.lastBaroError,
                      1000000UL / Board::Bmp581::kSampleRateHz, now);
  }
}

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
  const size_t backlogThreshold = (bleOutput.capacity() - kUsbReplyBytes) / 2;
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

// Apply link changes separately from sensor calibration and sampling.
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

// The command dispatcher routes these unfiltered lines to the issuing link.
void printHelp() {
  LOGln("%s", kHelpBorder);
  LOGln("| %-56s %22s |", "MediBrick Activity v2 Firmware", kFirmwareVersion);
  LOGln("%s", kHelpBorder);
  for (const auto &line : kHelpRows) LOGln("%s", line);
}

void printCoefficients(Print &output, const char *command, const float *values, size_t count) {
  output.printf("# %s", command);
  for (size_t i = 0; i < count; ++i) {
    output.printf(i == 0 ? "%.9g" : ",%.9g", values[i]);
  }
  output.println();
}

void printFusionSettings(const Settings &profile, Print &output) {
  const auto &config = profile.fusion;
  const auto &calibration = config.calibration;
  output.printf("# Fusion magnetic input %s (%s). Sensor calibration %s (%s). Motion output %s (T%u).\n",
                config.useMagnetometer ? "on" : "off", config.useMagnetometer ? "FM" : "Fm",
                config.useCalibration ? "on" : "off", config.useCalibration ? "FC" : "Fc",
                config.motionOutput ? "on" : "off", static_cast<unsigned>(config.motionOutput));
  output.printf("# Local gravity %.7f m/s^2. Fgr%.7f\n", profile.gravityMps2, profile.gravityMps2);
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
  output.printf("# Stillness residual g, gyro deg/s, quiet ms. Ts%.6g,%.6g,%lu\n",
                s.accelG, s.gyroDps, static_cast<unsigned long>(s.quietMs));
}

void printSettings(const Settings &s, Print &output) {
  output.printf("# Measurement m%u %s. Autostart A%u.\n", static_cast<unsigned>(s.mode),
                measurementModeName(s.mode), static_cast<unsigned>(s.autostart));
  output.printf("# Host serial Ls%lu. I2C %lu kHz (%s).\n",
                static_cast<unsigned long>(s.hostSerialBaud),
                static_cast<unsigned long>(i2cClockHz(s) / 1000), s.fastI2c ? "LI" : "Li");
  output.printf("# BMI323 rate %lu Hz. R%lu\n",
                static_cast<unsigned long>(imuRateHz(s)), static_cast<unsigned long>(imuRateHz(s)));
  output.printf("# Accel g, average, mode, bandwidth divisor. Ia%u,%u,%u,%u\n",
                2U << s.accelRange, 1U << s.accelAverage, static_cast<unsigned>(s.accelMode),
                2U << s.accelBandwidth);
  output.printf("# Gyro dps, average, mode, bandwidth divisor. Ig%u,%u,%u,%u\n",
                static_cast<unsigned>(kGyroRanges[s.gyroRange]), 1U << s.gyroAverage,
                static_cast<unsigned>(s.gyroMode), 2U << s.gyroBandwidth);
  output.printf("# BMM350 Hz, average. Mr%.6g,%u\n", 1000000.0 / magPeriodUs(s), 1U << s.magAverage);
  output.printf("# GNSS requested update rate %u Hz. Gr%u\n", static_cast<unsigned>(s.gnssRateHz),
                static_cast<unsigned>(s.gnssRateHz));
  printFusionSettings(s, output);
  printStillnessSettings(s.stillness, output);
  output.printf("# Data links USB %s, BLE %s. La%u, nominal sensor rate %.2f rows/s\n",
                s.links.dataLinks & kDataUsb ? "on" : "off", s.links.dataLinks & kDataBle ? "on" : "off",
                static_cast<unsigned>(s.links.decimation), static_cast<double>(imuRateHz(s)) / s.links.decimation);
  output.printf("# BLE at boot %s, name %s, mode %s. Log level %u\n",
                s.links.bleEnabled ? "on" : "off", s.links.bleName, bleModeName(s.links.bleMode),
                static_cast<unsigned>(s.links.logLevel));
  if (s.links.blePower == kBlePowerAuto) output.println("# BLE transmit power: Lta (mode default)");
  else output.printf("# BLE transmit power: Lt%d dBm\n", s.links.blePower);
}

// Parse exactly the requested number of comma-separated values.
bool parseSettingsValues(const char *input, double *values, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    char *end = nullptr;
    values[i] = strtod(input, &end);
    if (end == input) return false;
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
  if (strcmp(command, "FM") == 0 || strcmp(command, "Fm1") == 0 ||
      strcmp(command, "Fm") == 0 || strcmp(command, "Fm0") == 0) {
    next.useMagnetometer = command[1] == 'M' || command[2] == '1';
    return true;
  }
  if (strcmp(command, "FC") == 0 || strcmp(command, "Fc1") == 0 ||
      strcmp(command, "Fc") == 0 || strcmp(command, "Fc0") == 0) {
    next.useCalibration = command[1] == 'C' || command[2] == '1';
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
  if (command[0] == 'R' || strncmp(command, "Ir", 2) == 0) {
    const char *rateValue = command + (command[0] == 'R' ? 1 : 2);
    uint8_t rate;
    if (!parseSettingsValues(rateValue, v, 1) || !doublingCode(v[0], 25, 4, rate)) return false;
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

// Loading a stored profile also applies its link settings when an I2C device
// cannot be configured. USB and BLE remain available for diagnosis.
bool applyProfile(const Settings &next, Print &output, CommandSource source,
                  SetupFailure *rejected = nullptr, bool atBoot = false) {
  const LinkSettings previous = settings.links;
  const bool keepGnss = !atBoot && next.mode != MeasurementMode::Off && gnss.requestedOn() &&
                        (next.mode == settings.mode || modeHasGnss(next.mode));
  if (!setMeasurementGnss(keepGnss, output)) return false;
  measurementRunning = atBoot ? next.autostart && modeHasAhrs(next.mode) :
                       (measurementRunning && modeHasAhrs(next.mode)) || (next.mode == MeasurementMode::Gnss && keepGnss);
  const bool sensorsApplied = applySettings(next, output, rejected);
  settings.mode = next.mode;
  settings.autostart = next.autostart;
  settings.links = next.links;
  settings.hostSerialBaud = next.hostSerialBaud;
  settings.gnssRateHz = next.gnssRateHz;
  gnss.requestRate(settings.gnssRateHz);
  applyLocalMeasurement(output, false);
  resetMeasurementHeaders();
  applyLinkSettings(previous, source);
  if (!sensorsApplied) output.println("# Link settings applied. Sensor profile was rejected.");
  return sensorsApplied;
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

void printBarometer(Print &output) {
  output.printf("# BMP581 %s. Sea-level reference %.2f mbar.\n",
                zeroPressureMbar > 0 ? "zeroed" : "absolute", seaLevelPressureMbar);
  const auto *sample = acquisition.recentBarometer();
  if (!sample) {
    output.println("# No fresh BMP581 sample.");
    return;
  }
  const auto value = barometerReadout(sample->pressurePa);
  output.printf("# Pressure %.3f mbar (absolute %.3f mbar), altitude %.2f m, temperature %.2f C\n",
                value.pressureMbar, value.absoluteMbar, value.altitudeM, sample->temperatureC);
}

void handleBarometerCommand(const char *command, Print &output) {
  if (strcmp(command, "Qz") == 0) {
    const auto *sample = acquisition.recentBarometer();
    if (!sample) {
      output.println("# Cannot zero BMP581 without a fresh pressure sample.");
      return;
    }
    zeroPressureMbar = sample->pressurePa / 100.0;
  } else if (strcmp(command, "Qa") == 0) {
    zeroPressureMbar = 0;
  } else if (strncmp(command, "Qp", 2) == 0) {
    double pressure;
    if (!parseSettingsValues(command + 2, &pressure, 1) ||
        !(pressure >= FLT_MIN && pressure <= FLT_MAX)) {
      output.println("# Use Qp<mbar> with a positive sea-level pressure, e.g. Qp1013.25.");
      return;
    }
    seaLevelPressureMbar = pressure;
  } else if (strcmp(command, "Q") != 0) {
    output.println("# Use Q, Qz, Qa or Qp<mbar>.");
    return;
  }
  printBarometer(output);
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
  output.printf("# GNSS %s, %lu USB records dropped\n", message,
                static_cast<unsigned long>(usbGnssDropped));
  output.printf("# GNSS last receiver error: %s\n",
                status.lastErrorOperation ? status.lastErrorOperation : "none");
  if (!details) return;
  output.printf("# GNSS power %s (requested %s)\n", status.state == State::Off ? "off" : "on",
                gnss.requestedOn() ? "on" : "off");
  if (status.versionKnown) {
    output.printf("# Receiver firmware %u.%02u\n", static_cast<unsigned>(status.firmwareMajor),
                  static_cast<unsigned>(status.firmwareMinor));
  }
  if (status.havePvt) {
    output.printf("# NAV-PVT age %lu ms\n", static_cast<unsigned long>(age));
  } else {
    output.println("# NAV-PVT age unavailable");
  }
  output.printf("# NAV-PVT rate requested %u Hz", static_cast<unsigned>(settings.gnssRateHz));
  if (status.configuredRateHz > 0) {
    output.printf(", configured %u Hz", static_cast<unsigned>(status.configuredRateHz));
  }
  if (fresh && status.sampleIntervalUs > 0) {
    output.printf(", observed %.2f samples/s\n", 1.0e6 / status.sampleIntervalUs);
  } else {
    output.println(", observed rate unavailable");
  }
  if (fresh) {
    output.printf("# Fix type %u, %u satellites used\n", static_cast<unsigned>(status.pvt.fixType),
                  static_cast<unsigned>(status.pvt.numSV));
  }
}

void handleGnssCommand(const char *command, Print &output) {
  if (strcmp(command, "G") == 0) {
    const auto status = gnss.status();
    output.println(kUsbGnssHeader);
    if (!gnss.requestedOn() || !status.havePvt || millis() - status.receivedMs >= GnssReceiver::kPvtTimeoutMs) {
      output.println("# No fresh GNSS record. Send Gs for status.");
      return;
    }
    char row[kGnssRowBytes];
    const int length = formatGnssRecord(status, row, sizeof(row));
    if (length > 0 && static_cast<size_t>(length) < sizeof(row)) output.print(row);
  } else if (strcmp(command, "Gs") == 0) {
    printGnssStatus(output, true);
  } else if (strncmp(command, "Gr", 2) == 0) {
    double value;
    if (!parseSettingsValues(command + 2, &value, 1) || !(value >= 1 && value <= GnssReceiver::kMaxRateHz) ||
        std::floor(value) != value) {
      output.println("# Use Gr1, Gr2, or Gr3 for NAV-PVT updates per second.");
      return;
    }
    settings.gnssRateHz = static_cast<uint8_t>(value);
    gnss.requestRate(settings.gnssRateHz);
    output.printf("# GNSS requested %u Hz. Send Gs for status or Ps to save.\n",
                  static_cast<unsigned>(settings.gnssRateHz));
  } else if (strcmp(command, "G1") == 0) {
    if (GnssBoard::kReceiver != GnssBoard::Receiver::MaxM10s) {
      output.println("# MAX-M10S is not selected in the board profile.");
    } else {
      if (setMeasurementGnss(true, output)) {
        if (settings.mode == MeasurementMode::Gnss) measurementRunning = true;
        output.println("# GNSS power-on requested.");
      }
    }
  } else if (strcmp(command, "G0") == 0) {
    if (setMeasurementGnss(false, output)) {
      if (settings.mode == MeasurementMode::Gnss) measurementRunning = false;
      output.println("# GNSS power-off requested.");
    }
  } else {
    output.println("# Use G for CSV, Gs for status, G1/G0 for power or Gr<Hz> for update rate.");
  }
}

void printMeasurementState(Print &output) {
  output.printf("# Measurement m%u %s, %s, autostart %s, GNSS %s.\n",
                static_cast<unsigned>(settings.mode), measurementModeName(settings.mode),
                measurementRunning ? "running" : "stopped", settings.autostart ? "on" : "off",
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
      output.println("# Use A0 or A1 for measurement autostart off or on.");
      return;
    }
    settings.autostart = value == 1;
    output.printf("# Autostart %s. Save with Ps.\n", settings.autostart ? "on" : "off");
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
      output.println("# Use m0 off, m1-m4 AHRS/GNSS, or m5-m7 Fusion. Send ? for modes.");
      return;
    }
    mode = static_cast<MeasurementMode>(static_cast<uint8_t>(value));
  }

  const bool active = measurementRunning || gnss.requestedOn();
  const bool start = selecting ? mode != MeasurementMode::Off : action == '>' || (action == '.' && !active);
  if (start && mode == MeasurementMode::Off) {
    output.println("# Nothing to start in m0. Select m1 through m7.");
    return;
  }
  if (!selecting && !start && !active) {
    output.println("# Already stopped.");
    return;
  }

  const bool wantGnss = start && (modeHasGnss(mode) || (!selecting && gnss.requestedOn()));
  if (!selecting && start && measurementRunning && gnss.requestedOn() == wantGnss &&
      (!modeHasAhrs(mode) || fusionReady) && (!modeHasBarometer(mode) || acquisition.isBarometerReady())) {
    output.println("# Already running.");
    return;
  }
  if (!setMeasurementGnss(wantGnss, output)) return;
  settings.mode = mode;
  measurementRunning = start;
  const bool localReady = applyLocalMeasurement(output, true);
  resetMeasurementHeaders();
  if (selecting) printMeasurementState(output);
  output.println(!start ? "# Stopped." : localReady ? "# Started." : "# Started with unavailable sensors.");
}

// Render the stored boot state even after a command changes the live profile.
void printBootReport(Print &output) {
  output.printf("# Boot %s, settings %s, GNSS off, BLE %s\n",
                bootReport.wokeFromButton ? "D12 wake" : "startup", bootReport.profileSource,
                bootReport.bleReady ? "started" : bootReport.profile.links.bleEnabled ? "failed to start" : "off");
  output.printf("# Boot measurement m%u %s, %s, autostart %s\n",
                static_cast<unsigned>(bootReport.profile.mode), measurementModeName(bootReport.profile.mode),
                bootReport.measurementRunning ? "running" : "stopped", bootReport.profile.autostart ? "on" : "off");
  output.printf("# Boot host serial setting %lu baud, I2C %lu kHz\n",
                static_cast<unsigned long>(bootReport.profile.hostSerialBaud),
                static_cast<unsigned long>(i2cClockHz(bootReport.profile) / 1000));
  if (bootReport.rejectedProfile.operation) {
    output.printf("# Boot saved profile failed at %s (status %d)\n",
                  bootReport.rejectedProfile.operation, bootReport.rejectedProfile.status);
  }
  const bool ahrsExpected = bootReport.measurementRunning && modeHasAhrs(bootReport.profile.mode);
  const bool barometerExpected = bootReport.measurementRunning && modeHasBarometer(bootReport.profile.mode);
  output.printf("# Boot BMI323 0x%02X and BMM350 0x%02X %s\n",
                static_cast<unsigned>(Board::Bmi323::kAddress), static_cast<unsigned>(Board::Bmm350::kAddress),
                !ahrsExpected ? "idle" : bootReport.motionSetup.operation ? "setup failed" : "ready");
  if (ahrsExpected && bootReport.motionSetup.operation) {
    output.printf("# Boot sensor setup failed at %s (status %d)\n",
                  bootReport.motionSetup.operation, bootReport.motionSetup.status);
  } else if (ahrsExpected) {
    const auto &profile = bootReport.profile;
    output.printf("# Boot BMI323 %lu Hz, accel %ug avg %u mode %u, gyro %u dps avg %u mode %u\n",
                  static_cast<unsigned long>(imuRateHz(profile)), 2U << profile.accelRange,
                  1U << profile.accelAverage, static_cast<unsigned>(profile.accelMode),
                  static_cast<unsigned>(kGyroRanges[profile.gyroRange]), 1U << profile.gyroAverage,
                  static_cast<unsigned>(profile.gyroMode));
    output.printf("# Boot BMM350 %.6g Hz, average %u\n", 1000000.0 / magPeriodUs(profile), 1U << profile.magAverage);
  }
  if (!barometerExpected) {
    output.printf("# Boot BMP581 0x%02X idle\n", static_cast<unsigned>(Board::Bmp581::kAddress));
  } else if (bootReport.barometerSetup.operation) {
    output.printf("# Boot BMP581 0x%02X failed at %s (status %d)\n",
                  static_cast<unsigned>(Board::Bmp581::kAddress), bootReport.barometerSetup.operation,
                  bootReport.barometerSetup.status);
  } else {
    output.printf("# Boot BMP581 0x%02X ready at %.6g Hz\n", static_cast<unsigned>(Board::Bmp581::kAddress),
                  static_cast<double>(Board::Bmp581::kSampleRateHz));
  }
  output.printf("# Boot Fusion %s\n", !ahrsExpected ? "idle" : bootReport.fusionReady ? "ready" :
                bootReport.motionSetup.operation ? "waiting for sensor setup" : "failed to start");
}

// Print current counters and retain the last driver error after recovery.
void printSensorStatus(Print &output, const char *name, const SensorHealth &health, SensorCounts counts,
                       double requestedHz, const char *operation, int8_t lastError);
void printSensorStatus(Print &output, const char *name, const SensorHealth &health, SensorCounts counts,
                       double requestedHz, const char *operation, int8_t lastError) {
  output.printf("# %s %.6g Hz requested", name, requestedHz);
  if (health.rateMeasured) output.printf(", %.2f Hz observed", static_cast<double>(health.observedHz));
  if (health.haveSample) output.printf(", last sample %lu ms ago", static_cast<unsigned long>(millis() - health.lastSampleMs));
  else output.print(", no valid sample yet");
  if (health.fault) output.printf(", %s", health.fault);
  output.printf("\n# %s %lu edges, %lu samples, %lu missed, %lu read errors", name,
                static_cast<unsigned long>(counts.edges), static_cast<unsigned long>(counts.samples),
                static_cast<unsigned long>(counts.missed), static_cast<unsigned long>(counts.errors));
  if (counts.errors) output.printf(", last error at %s (status %d)\n", operation, lastError);
  else output.print(", last error none\n");
}

bool useShortPanelTimeout() {
  return panelTimeoutOverrideMs == 1;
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
  output.printf("# Internal heap minimum since boot %zu bytes, largest free block now %zu bytes\n",
                heap_caps_get_minimum_free_size(kResourceHeapCaps), heap_caps_get_largest_free_block(kResourceHeapCaps));
  const int64_t windowStartUs = esp_timer_get_time() - kResourceHistoryUs;
  const auto &latest = resourceHistory[(nextResourceSample + kResourceSampleCount - 1) % kResourceSampleCount];
  if (!latest.endUs || latest.endUs <= windowStartUs) {
    output.println("# Resource history waiting for a sample");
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
  output.printf("# Resource history last 10 s (%zu samples), free heap %zu..%zu bytes, largest block %zu..%zu bytes\n",
                count, minimum.freeHeap, maximum.freeHeap, minimum.largestBlock, maximum.largestBlock);
  output.printf("# Main loop %.0f passes/s average (%.0f..%.0f)\n",
                static_cast<double>(totalPasses) * 1000000 / totalUs, minLoopHz, maxLoopHz);
#ifdef ACTIVITY_CPU_RUNTIME_STATS
  for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
    output.printf("# CPU core %d busy %.1f%% latest (%.1f..%.1f%%)\n", static_cast<int>(core),
                  latest.cpuBusy[core], minimum.cpuBusy[core], maximum.cpuBusy[core]);
  }
#else
  output.println("# CPU load unavailable with this FreeRTOS build");
#endif
}

// Report the retained boot result and the live state of each subsystem.
void printSystemInfo(Print &output) {
  output.printf("# MediBrick Activity v2 firmware %s\n", kFirmwareVersion);
  output.printf("# Host %s, uptime %lu s, free heap %zu bytes\n",
                ESP.getChipModel(), millis() / 1000UL, heap_caps_get_free_size(kResourceHeapCaps));
  printResourceInfo(output);
  output.printf("# I2C SDA D%u, SCL D%u, %lu Hz selected%s\n",
                static_cast<unsigned>(Board::I2c::kSda),
                static_cast<unsigned>(Board::I2c::kScl),
                static_cast<unsigned long>(i2cClockHz(settings)),
                acquisition.isBusClockConfirmed() ? "" : " (controller state unconfirmed)");
  output.printf("# Host serial setting for next boot %lu baud\n",
                static_cast<unsigned long>(settings.hostSerialBaud));
  printBootReport(output);
  printMeasurementState(output);
  output.printf("# USB telemetry %s, %lu bytes queued, %lu rows dropped\n",
                usbDataEnabled() ? "on" : "off",
                static_cast<unsigned long>(usbOutput.available()),
                static_cast<unsigned long>(usbRowsDropped));
  output.printf("# USB diagnostic lines dropped, firmware %lu, BLE library %lu\n",
                static_cast<unsigned long>(firmwareDiagnostics.droppedLines()),
                static_cast<unsigned long>(bleDiagnostics.droppedLines()));
  const char *bleState = !bleOn ? "off" : bleSubscribed ? "subscribed" :
                         ble.isConnected() ? "connected, awaiting subscription" : "advertising";
  output.printf("# BLE %s. %lu bytes queued, %lu sensor rows and %lu GNSS records dropped, %lu stall restarts\n",
                bleState, static_cast<unsigned long>(bleOutput.available()),
                static_cast<unsigned long>(bleRowsDropped), static_cast<unsigned long>(bleGnssDropped),
                static_cast<unsigned long>(bleStallRestarts));
  printGnssStatus(output, false);
  const auto &stats = acquisition.stats();
  if (!measurementRunning || !modeHasBarometer(settings.mode)) output.println("# BMP581 idle");
  if (const char *operation = acquisition.failedBarometerOperation()) {
    output.printf("# BMP581 setup failed at %s (status %d)\n", operation, acquisition.barometerSetupStatus());
  }
  const bool ahrsExpected = measurementRunning && modeHasAhrs(settings.mode);
  if (!ahrsExpected) {
    output.println("# BMI323/BMM350 idle");
  } else if (!acquisition.isReady()) {
    output.printf("# BMI323/BMM350 setup failed at %s (status %d)\n",
                  acquisition.failedOperation(), acquisition.failedStatus());
  }
  printSensorStatus(output, "BMI323", imuHealth, imuCounts(stats), imuRateHz(settings),
                    "readSample", stats.lastImuError);
  printSensorStatus(output, "BMM350", magHealth, magCounts(stats), 1000000.0 / magPeriodUs(settings),
                    "readSample", stats.lastMagError);
  printSensorStatus(output, "BMP581", baroHealth, baroCounts(stats), Board::Bmp581::kSampleRateHz,
                    stats.lastBaroErrorOperation, stats.lastBaroError);
  output.printf("# Maximum I2C acquisition service time %lu us\n", static_cast<unsigned long>(maxAcquisitionUs));
  const auto &battery = panel.battery();
  if (battery.valid) {
    output.printf("# Battery %.0f%%, %.2f V, %+.1f%%/h\n",
                  battery.percent, battery.voltage, battery.changePerHour);
  } else {
    output.printf("# Battery %s\n", panel.hasGauge() ? "reading unavailable" : "MAX17048 unavailable");
  }
  output.printf("# OLED %s, %lu display and %lu battery I2C errors, max panel service %lu us\n",
                panel.hasDisplay() ? "ready" : "unavailable",
                static_cast<unsigned long>(panel.displayErrors()),
                static_cast<unsigned long>(panel.batteryErrors()),
                static_cast<unsigned long>(panel.maxServiceUs()));
  output.printf("# OLED 0x%02X probe failures %lu, last probe Wire status %u\n", Board::Panel::kOledAddress,
                static_cast<unsigned long>(panel.displayProbeFailures()), panel.displayProbeStatus());
  output.printf("# Panel/gauge I2C timeout %u ms (%s)\n", useShortPanelTimeout() ? 1U : 2U,
                panelTimeoutOverrideMs ? "bench override" : "default");
  output.printf("# Fusion %s, %lu skipped (%lu duplicate, %lu invalid), %lu timing gaps\n",
                !ahrsExpected ? "idle" : !fusionReady ? "unavailable" : fusion.flags().startup ? "converging" : "running",
                static_cast<unsigned long>(fusionSkipped),
                static_cast<unsigned long>(fusionDuplicateTimestamps), static_cast<unsigned long>(fusionInvalidSamples),
                static_cast<unsigned long>(fusionGaps));
  output.printf("# Fusion sensor calibration %s (%s). Motion output %s.\n",
                settings.fusion.useCalibration ? "on" : "off", settings.fusion.useCalibration ? "FC" : "Fc",
                settings.fusion.motionOutput ? "on" : "off");
  const char *magnetic = !settings.fusion.useMagnetometer ? "disabled" :
                         !fusionReady || !fusion.hasFreshMagnetometer() ? "unavailable" :
                         fusion.diagnostics().magnetometerIgnored ? "rejected" : "used";
  output.printf("# Fusion magnetic feedback %s, %lu updates without a fresh field\n", magnetic,
                static_cast<unsigned long>(fusionMagMissing));
}

// Stethoscope link commands. A new device name is staged until the next
// radio start. Mode changes and automatic transmit power restart an active link.
void handleLinkCommand(const char *command, CommandReply &output, CommandSource source);
void handleLinkCommand(const char *command, CommandReply &output, CommandSource source) {
  auto &link = settings.links;
  double value;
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
    if (!parseSettingsValues(command + 2, &value, 1) || !(value >= 0 && value <= 3) ||
        std::floor(value) != value) {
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
      if (!parseSettingsValues(command + 2, &value, 1) || !(value >= kBlePowerMin && value <= kBlePowerMax) ||
          std::floor(value) != value) {
        output.println("# Use Lt<-24..9> in dBm or Lta for the mode default.");
        return;
      }
      link.blePower = static_cast<int8_t>(value);
      if (bleOn) ble.setPower(link.blePower, PWR_ALL);
      output.printf("# BLE power requested %d dBm. Save with Ps.\n", link.blePower);
    }
  } else if (strncmp(command, "La", 2) == 0) {
    if (!parseSettingsValues(command + 2, &value, 1) || !(value >= 1 && value <= UINT8_MAX) ||
        std::floor(value) != value) {
      output.println("# Use La<1..255> to set sensor telemetry decimation.");
      return;
    }
    link.decimation = static_cast<uint8_t>(value);
    output.printf("# Sensor decimation %u, nominal %.2f rows/s per link. Save with Ps.\n",
                  static_cast<unsigned>(link.decimation), static_cast<double>(imuRateHz(settings)) / link.decimation);
  } else if (strncmp(command, "Ls", 2) == 0) {
    if (!parseSettingsValues(command + 2, &value, 1) ||
        !(value >= kMinSerialBaud && value <= kMaxSerialBaud) || std::floor(value) != value) {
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
    const uint32_t clockHz = fast ? kFastI2cHz : Board::I2c::kClockHz;
    if (!acquisition.setBusClock(Wire, clockHz)) {
      output.println("# I2C clock change failed. Send i for status.");
      return;
    }
    settings.fastI2c = fast;
    output.printf("# I2C clock set to %lu kHz. Save with Ps.\n", static_cast<unsigned long>(clockHz / 1000));
  } else if (strncmp(command, "Lw", 2) == 0) {
    if (!parseSettingsValues(command + 2, &value, 1) || (value != 0 && value != 1 && value != 2)) {
      output.println("# Use Lw0 for the default, Lw1 for 1 ms, or Lw2 for 2 ms.");
      return;
    }
    panelTimeoutOverrideMs = static_cast<uint8_t>(value);
    output.printf("# Panel/gauge I2C timeout %u ms (%s, current session).\n",
                  useShortPanelTimeout() ? 1U : 2U, panelTimeoutOverrideMs ? "bench override" : "default");
  } else {
    output.println("# Use LB, Lb, Lbs, Ln<name>, Lm<0..3>, Lt<dBm>, Lta, La<n>, Ls<baud>, Li, LI or Lw<0..2>.");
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

bool haveRecentImuSample() {
  return acquisition.isReady() && imuHealth.haveSample &&
         millis() - imuHealth.lastSampleMs < kMinimumSampleTimeoutMs;
}

void printImuSample(Print &output) {
  if (!haveRecentImuSample()) {
    output.println("# No fresh BMI323 sample.");
    return;
  }
  const auto &sample = acquisition.lastImuSample();
  const auto &accel = sample.accelG.axis;
  const auto &gyro = sample.gyroDps.axis;
  output.printf("# BMI323 body accel |a| %.5f g | XYZ %.5f, %.5f, %.5f g\n",
                FusionVectorNorm(sample.accelG), accel.x, accel.y, accel.z);
  output.printf("# BMI323 body gyro |w| %.3f deg/s | XYZ %.3f, %.3f, %.3f deg/s\n",
                FusionVectorNorm(sample.gyroDps), gyro.x, gyro.y, gyro.z);
}

void printMagneticSample(Print &output) {
  const auto *magnetic = acquisition.magneticAt(micros());
  if (!magnetic) {
    output.println("# No fresh BMM350 sample.");
    return;
  }
  const auto &field = magnetic->field.axis;
  output.printf("# BMM350 body |B| %.3f uT | XYZ %.3f, %.3f, %.3f uT\n",
                FusionVectorNorm(magnetic->field), field.x, field.y, field.z);
}

void printEulerSample(Print &output) {
  if (!fusionReady || !haveRecentImuSample()) {
    output.println("# No fresh Fusion attitude.");
    return;
  }
  const auto angles = fusion.eulerDegrees().angle;
  output.printf("# Fusion Euler roll %.2f, pitch %.2f, yaw %.2f deg%s\n",
                angles.roll, angles.pitch, angles.yaw, fusion.flags().startup ? " (converging)" : "");
  const auto &accel = fusion.motion().state().earthAccelerationMps2;
  output.printf("# Fusion residual acceleration |a| %.5f m/s^2 | NED %.5f, %.5f, %.5f m/s^2\n",
                FusionVectorNorm(accel), accel.axis.x, accel.axis.y, accel.axis.z);
}

void handleMotionCommand(const char *command, Print &output) {
  if (strcmp(command, "T") == 0) {
    output.printf("# Motion output %s.\n", settings.fusion.motionOutput ? "on" : "off");
    if (!fusionReady || !haveRecentImuSample()) {
      output.println("# No fresh motion data.");
      return;
    }
    const auto &motion = fusion.motion().state();
    const auto angles = fusion.eulerDegrees().angle;
    const auto gyro = gyroInNed(acquisition.lastImuSample().gyroDps);
    const auto &accel = motion.earthAccelerationMps2;
    const auto &velocity = motion.velocityMps.axis;
    const auto &position = motion.positionM.axis;
    output.printf("# Motion pose roll %.2f, pitch %.2f, yaw %.2f deg\n", angles.roll, angles.pitch, angles.yaw);
    output.printf("# Motion acceleration |a| %.4f m/s^2 | NED %.4f, %.4f, %.4f m/s^2\n",
                  FusionVectorNorm(accel), accel.axis.x, accel.axis.y, accel.axis.z);
    output.printf("# Motion angular rate |w| %.4f deg/s | NED %.4f, %.4f, %.4f deg/s\n",
                  FusionVectorNorm(gyro), gyro.axis.x, gyro.axis.y, gyro.axis.z);
    output.printf("# Motion NED velocity %.4f, %.4f, %.4f m/s\n", velocity.x, velocity.y, velocity.z);
    output.printf("# Motion NED position %.4f, %.4f, %.4f m\n", position.x, position.y, position.z);
    output.printf("# Motion state %s%s\n", fusionMoving ? "moving" : "not moving",
                  fusion.flags().startup ? " (Fusion converging)" : "");
  } else if (strcmp(command, "T0") == 0 || strcmp(command, "T1") == 0) {
    const bool enabled = command[1] == '1';
    if (settings.fusion.motionOutput != enabled) {
      settings.fusion.motionOutput = enabled;
      resetMeasurementHeaders();
    }
    output.printf("# Motion output %s. Send Ps to save.\n", enabled ? "on" : "off");
  } else if (strcmp(command, "Tz") == 0) {
    fusion.motion().reset();
    output.println("# Motion velocity and position zeroed.");
  } else if (strcmp(command, "Ts") == 0) {
    printStillnessSettings(settings.stillness, output);
  } else if (strncmp(command, "Ts", 2) == 0) {
    double values[3];
    if (!parseSettingsValues(command + 2, values, 3) ||
        !(values[0] > 0 && values[0] <= FLT_MAX && values[1] > 0 && values[1] <= FLT_MAX &&
          values[2] >= 0 && values[2] <= kMaxStillQuietMs && std::floor(values[2]) == values[2])) {
      output.println("# Invalid stillness settings. Use Ts<g>,<deg/s>,<quiet ms>.");
      return;
    }
    const StillnessSettings next{static_cast<float>(values[0]), static_cast<float>(values[1]),
                                 static_cast<uint32_t>(values[2])};
    if (!validStillness(next)) {
      output.println("# Stillness thresholds are outside the numeric range.");
      return;
    }
    settings.stillness = next;
    printStillnessSettings(settings.stillness, output);
    output.println("# Save with Ps.");
  } else {
    output.println("# Use T for motion, T0/T1 for output, Tz to zero, or Ts for stillness settings.");
  }
}

void saveCalibrationCapture(Print &output) {
  if (const char *error = calibrationCapture.save()) {
    output.printf("# %s\n", error);
  } else {
    output.printf("# Saved %u pairs to /activity-calibration.csv. Send Ce over USB to export.\n",
                  static_cast<unsigned>(calibrationCapture.count()));
  }
}

CommandSource calibrationPromptSource = CommandSource::Usb;
uint32_t calibrationBleSession = 0;
uint8_t calibrationPromptPhase = 0;

OutputQueue &calibrationReplyQueue();
OutputQueue &calibrationReplyQueue() {
  if (calibrationPromptSource == CommandSource::Ble && bleSubscribed && !bleChangePending &&
      calibrationBleSession == handledBleSessionChanges && calibrationBleSession == bleSessionChanges.load()) {
    return bleOutput;
  }
  return usbOutput;
}

void printCalibrationGuide(const CalibrationCapture::Guide &guide, Print &output) {
  if (!guide.pose) return;
  output.printf("# Calibration step %u/%u. %s.\n", static_cast<unsigned>(guide.step),
                static_cast<unsigned>(CalibrationCapture::kStepCount),
                guide.holding ? "Hold still" : "Turn slowly");
  output.printf("# %s\n", guide.holding ? guide.pose->target : guide.pose->turn);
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
  output.printf("# Accelerometer target %.7f m/s^2 (%.7f g, %s).\n", reference.mps2,
                reference.mps2 / UUtzinger_Motion::kStandardGravity, source);
  if (reference.magneticUt > 0.0f) {
    output.printf("# Magnetometer target %.3f uT (WMM2025).\n", reference.magneticUt);
  }
}

void handleCalibrationSiteCommand(const char *command, Print &output) {
  auto &site = settings.calibrationSite;
  if (strcmp(command, "Cl0") == 0) {
    site = {};
    output.println("# Calibration site cleared. Send Ps to save.");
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
      output.println("# Use Cl<latitude>,<longitude>[,<ellipsoid_height_m>[,<decimal_year>]].");
      return;
    }
    const CalibrationSite next{static_cast<float>(values[0]), static_cast<float>(values[1]),
                               static_cast<float>(values[2]), static_cast<float>(values[3])};
    if (!next.valid()) {
      output.println("# Invalid site. Check coordinates, WMM2025 year (2025 to 2030), and height.");
      return;
    }
    site = next;
    output.println("# Calibration site set. Send Ps to save.");
  }
  if (!site.configured()) {
    output.println("# No calibration site configured. Send ? for Cl syntax.");
    return;
  }
  const auto expected = evaluateCalibrationSite(site);
  output.printf("# Site %.7f, %.7f, ellipsoid height %.2f m, year %.4f.\n",
                site.latitudeDeg, site.longitudeDeg, site.heightM, site.decimalYear);
  output.printf("# Gravity %.7f m/s^2. WMM2025 total field %.3f uT.\n",
                expected.gravityMps2, expected.magneticUt);
  output.printf("# WMM2025 NED %.3f, %.3f, %.3f uT. Declination %.2f deg, inclination %.2f deg.\n",
                expected.northUt, expected.eastUt, expected.downUt, expected.declinationDeg, expected.inclinationDeg);
}

void printCalibrationFitResults(Print &output) {
  printCalibrationGravity(output);
  const auto &selection = calibrationCapture.accelSelection();
  output.printf("# Accelerometer: %u/%u steady holds, %u distinct poses, %u/6 axis directions covered.\n",
                static_cast<unsigned>(selection.usableHolds), static_cast<unsigned>(CalibrationCapture::kStepCount),
                static_cast<unsigned>(selection.count), static_cast<unsigned>(__builtin_popcount(selection.faceMask)));
  const auto &accel = calibrationCapture.accelFitResult();
  using AccelStatus = CalibrationCapture::AccelFitStatus;
  switch (accel.status) {
    case AccelStatus::TooFewPoses: output.println("# Accelerometer fit needs at least 6 distinct poses."); break;
    case AccelStatus::IllConditioned: output.printf("# Accelerometer fit ill-conditioned (QR %.3g).\n", accel.condition); break;
    case AccelStatus::InvalidModel: output.println("# Accelerometer fit did not yield a valid ellipsoid."); break;
    case AccelStatus::Ready:
      output.printf("# Accelerometer candidate. RMS %.5g g, peak %.5g g, QR condition %.3g.\n",
                    accel.rmsG, accel.peakG, accel.condition);
      printCoefficients(output, "Fao", accel.offsetG.array, 3);
      printCoefficients(output, "Fas", accel.sensitivity.array, 3);
      output.printf("# Fgr%.7f\n", calibrationCapture.calibrationReference().mps2);
      break;
  }

  const auto &mag = calibrationCapture.magFitResult();
  using MagStatus = CalibrationCapture::MagFitStatus;
  switch (mag.status) {
    case MagStatus::NoSamples: output.println("# No magnetometer samples."); break;
    case MagStatus::TooFewSamples: output.println("# Magnetometer fit needs at least 10 samples."); break;
    case MagStatus::AwaitingSolver: output.println("# Magnetometer fit awaiting solver."); break;
    case MagStatus::IllConditioned: output.printf("# Magnetometer fit ill-conditioned (QR %.3g).\n", mag.condition); break;
    case MagStatus::SolverFailed: output.println("# Magnetometer solver failed."); break;
    case MagStatus::InvalidModel: output.println("# Magnetometer fit did not yield a valid ellipsoid."); break;
    case MagStatus::Disturbed:
      output.printf("# Magnetometer fit flagged a sustained disturbance (%u downweighted of %u).\n",
                    static_cast<unsigned>(mag.downweighted), static_cast<unsigned>(mag.samples));
      break;
    case MagStatus::OutOfMemory: output.println("# Not enough RAM for the magnetometer residuals."); break;
    case MagStatus::Ready:
      output.printf("# Magnetometer candidate. %u samples, %u downweighted, %u/8 octants, QR condition %.3g.\n",
                    static_cast<unsigned>(mag.samples), static_cast<unsigned>(mag.downweighted),
                    static_cast<unsigned>(__builtin_popcount(mag.octantMask)), mag.condition);
      output.printf("# Field %.4g uT, RMS %.4g uT, peak %.4g uT.\n", mag.model.fieldUt, mag.rmsUt, mag.peakUt);
      if (calibrationCapture.calibrationReference().magneticUt > 0.0f) {
        output.printf("# Volume-preserving fit field %.4g uT before WMM2025 scaling.\n", mag.volumePreservingFieldUt);
      }
      printCoefficients(output, "Fmo", mag.model.hardIronUt.array, 3);
      output.println("# Fms1,1,1");
      printCoefficients(output, "Fmm", mag.model.softIron.array, 9);
      break;
  }
}

void handleCalibrationCommand(const char *command, Print &output, CommandSource source) {
  if (strcmp(command, "C") == 0) {
    if (calibrationCapture.recording()) {
      const uint32_t nowUs = micros();
      output.printf("# Calibration capture: %lu s remaining, %u pairs.\n",
                    static_cast<unsigned long>(calibrationCapture.remainingSeconds(nowUs)),
                    static_cast<unsigned>(calibrationCapture.count()));
      printCalibrationGravity(output);
      printCalibrationGuide(calibrationCapture.guide(nowUs), output);
    } else if (calibrationCapture.pendingSave()) {
      output.printf("# %u pairs in RAM. Send Cw to save or Ce over USB to export.\n",
                    static_cast<unsigned>(calibrationCapture.count()));
      printCalibrationFitResults(output);
    } else if (calibrationCapture.count()) {
      output.printf("# Last capture saved with %u pairs. Send Ce over USB to export.\n",
                    static_cast<unsigned>(calibrationCapture.count()));
      printCalibrationFitResults(output);
    } else {
      output.println("# No capture running. Send C1 to start or Ce over USB to export a saved capture.");
    }
  } else if (strncmp(command, "Cl", 2) == 0) {
    handleCalibrationSiteCommand(command, output);
  } else if (strcmp(command, "C1") == 0) {
    if (!measurementRunning || !acquisition.isReady()) {
      output.println("# Start an AHRS or Fusion measurement mode before calibration capture.");
    } else {
      const auto reference = captureReference();
      const uint32_t nowUs = micros();
      if (const char *error = calibrationCapture.start(nowUs, reference)) {
        output.printf("# %s\n", error);
        return;
      }
      calibrationPromptSource = source;
      calibrationBleSession = handledBleSessionChanges;
      const auto guide = calibrationCapture.guide(nowUs);
      calibrationPromptPhase = guide.phase();
      panelTextDirty = true;
      output.println("# Capturing for 120 s. Follow the turn and hold prompts. Send C for progress.");
      printCalibrationGravity(output);
      printCalibrationGuide(guide, output);
    }
  } else if (strcmp(command, "C0") == 0) {
    if (calibrationCapture.exporting()) {
      output.println("# Wait for the USB calibration export to finish.");
    } else {
      calibrationCapture.discard();
      panelTextDirty = true;
      output.println("# Calibration RAM capture cleared.");
    }
  } else if (strcmp(command, "Cw") == 0) {
    saveCalibrationCapture(output);
  } else if (strcmp(command, "Ce") == 0) {
    if (source != CommandSource::Usb) {
      output.println("# Send Ce over USB to export the calibration CSV.");
    } else if (const char *error = calibrationCapture.startExport()) {
      output.printf("# %s\n", error);
    } else {
      output.println("# CALIBRATION CSV BEGIN");
    }
  } else {
    output.println("# Use C1 to start, C for status, Cl for site, C0 to discard RAM, Cw to save, or Ce to export.");
  }
}

void serviceCalibrationCapture() {
  const uint32_t nowUs = micros();
  if (calibrationCapture.finishIfDue(nowUs)) {
    panelTextDirty = true;
    commandReply.clear();
    if (!calibrationCapture.count()) {
      commandReply.println("# Calibration capture finished without any paired readings.");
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
  if (!Serial) {
    calibrationCapture.endExport();
    return;
  }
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
      case '?': printHelp(); return;
      case 'i': printSystemInfo(output); return;
      case 's': printSettings(settings, output); return;
      case 'I': printImuSample(output); return;
      case 'M': printMagneticSample(output); return;
      case 'F': printEulerSample(output); return;
      case '.':
      case '>':
      case '<': handleMeasurementCommand(input, output); return;
      case 'x':
        dataReporting = false;
        gnss.requestPower(false);
        rebootPending = true;
        if (bleOn || bleChangePending) scheduleBleChange(source);
        rebootRequestedMs = millis();
        output.println("# Rebooting.");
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
  if (*input == 'L') {
    handleLinkCommand(input, output, source);
    return;
  }
  if (*input == 'l') {
    double level;
    if (parseSettingsValues(input + 1, &level, 1) && level >= 0 && level <= LOG_LEVEL_NONE &&
        std::floor(level) == level) {
      settings.links.logLevel = static_cast<uint8_t>(level);
      logSetLevel(settings.links.logLevel);
      output.printf("# Log level %u. Save with Ps.\n", static_cast<unsigned>(settings.links.logLevel));
    } else {
      output.println("# Use l<0..5> for debug through none.");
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
      output.println("# Invalid Fusion setting. Send ? for choices.");
    } else if (applySettings(next, output)) {
      output.println("# Fusion settings applied. Send Ps to save.");
      printFusionSettings(settings, output);
    }
    return;
  }
  if (*input == 'R' || *input == 'I' || *input == 'M') {
    Settings next = settings;
    if (!editEngineeringSettings(input, next)) {
      output.println("# Invalid sensor command. Send ? for choices.");
    } else if (applySettings(next, output)) {
      output.println("# Sensor settings applied. Send Ps to save.");
      printSettings(settings, output);
    }
    return;
  }
  output.println("# Unknown command. Send ? for help.");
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
  char chunk[kUsbWriteBytesPerPass];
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
  char chunk[kUsbWriteBytesPerPass];
  const size_t pending = bleOutput.peek(chunk, min(ble.writeAvailable(), sizeof(chunk)));
  if (pending != 0) {
    const size_t sent = ble.writeNonBlocking(reinterpret_cast<const uint8_t *>(chunk), pending);
    bleOutput.consume(sent);
  }
}

constexpr gpio_num_t kRtcButton = static_cast<gpio_num_t>(Board::kWakeButton);
constexpr gpio_num_t kRtcGnssEnable = static_cast<gpio_num_t>(GnssBoard::kPowerEnable);
constexpr uint32_t kGnssSleepTimeoutMs = 3000;
constexpr uint32_t kSleepNoticeMs = 150;
bool buttonRawPressed = false;
bool buttonPressed = false;
bool ignoreButtonRelease = false;
uint32_t buttonChangedMs = 0;
uint32_t buttonPressedMs = 0;
enum class PanelPage : uint8_t { Overview, Pressure, Fusion, Gnss, Battery, Acceleration, Gyroscope, Magnetometer,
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
  return health.haveSample ? "RUN" : "WAIT";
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

void renderFusionPage(ActivityPanelText &text, uint32_t now) {
  auto &lines = text.lines;
  const bool active = measurementRunning && modeHasAhrs(settings.mode);
  if (!active || !fusionReady || !imuHealth.haveSample || imuHealth.fault ||
      now - imuHealth.lastSampleMs >= kMinimumSampleTimeoutMs) {
    snprintf(lines[0], sizeof(lines[0]), "Fusion");
    snprintf(lines[1], sizeof(lines[1]), "%s",
             !active ? "AHRS off" : imuHealth.fault ? "IMU error" : "Waiting for AHRS");
    return;
  }
  const auto angles = fusion.eulerDegrees().angle;
  snprintf(lines[0], sizeof(lines[0]), "Roll  %+.1f deg", angles.roll);
  snprintf(lines[1], sizeof(lines[1]), "Pitch %+.1f deg", angles.pitch);
  snprintf(lines[2], sizeof(lines[2]), "Yaw   %+.1f deg", angles.yaw);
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

void renderBodyVector(ActivityPanelText &text, const char *label, const char *unit, FusionVector vector) {
  auto &lines = text.lines;
  snprintf(lines[0], sizeof(lines[0]), "%s %.4g %s", label, FusionVectorNorm(vector), unit);
  for (size_t axis = 0; axis < 3; ++axis) {
    snprintf(lines[axis + 1], sizeof(lines[axis + 1]), "%c %+.5g", "XYZ"[axis], vector.array[axis]);
  }
}

void renderImuVectorPage(ActivityPanelText &text, bool gyro) {
  if (haveRecentImuSample() && !imuHealth.fault) {
    const auto &sample = acquisition.lastImuSample();
    renderBodyVector(text, gyro ? "|Gyr|" : "|Accel|", gyro ? "deg/s" : "g", gyro ? sample.gyroDps : sample.accelG);
  } else {
    snprintf(text.lines[0], sizeof(text.lines[0]), "%s", gyro ? "Gyroscope" : "Accelerometer");
    snprintf(text.lines[1], sizeof(text.lines[1]), "%s", "No fresh BMI323 data");
  }
}

void renderMagneticPage(ActivityPanelText &text, uint32_t nowUs) {
  const auto *magnetic = acquisition.magneticAt(nowUs);
  if (magnetic && !magHealth.fault) {
    renderBodyVector(text, "|Mag|", "uT", magnetic->field);
  } else {
    snprintf(text.lines[0], sizeof(text.lines[0]), "Magnetometer");
    snprintf(text.lines[1], sizeof(text.lines[1]), "No fresh BMM350 data");
  }
}

void renderBatteryPage(ActivityPanelText &text) {
  auto &lines = text.lines;
  const auto &battery = panel.battery();
  if (!battery.valid) {
    snprintf(lines[0], sizeof(lines[0]), "Battery");
    snprintf(lines[1], sizeof(lines[1]), "%s", panel.hasGauge() ? "No valid reading" : "Gauge unavailable");
    return;
  }
  text.batteryLayout = true;
  text.batteryPercent = static_cast<uint8_t>(std::lround(std::fmin(100.0f, std::fmax(0.0f, battery.percent))));
  const float rate = battery.changePerHour;
  const float magnitude = std::fabs(rate);
  const long pixels = std::lround(std::fmin(magnitude, 10.0f) * 3.0f);
  text.chargeBarPixels = static_cast<int8_t>((rate < 0 ? -1 : 1) *
                          (pixels == 0 && magnitude > 0.05f ? 1 : pixels));
  snprintf(lines[0], sizeof(lines[0]), "%+.1f%%/h", rate);
  snprintf(lines[1], sizeof(lines[1]), "%u%% %.2fV", static_cast<unsigned>(text.batteryPercent), battery.voltage);
}

// Build the 128x32 screen from cached state so drawing never performs sensor reads.
void refreshPanelText(uint32_t now, bool sleepPrompt) {
  ActivityPanelText text{};
  auto &lines = text.lines;
  const auto &battery = panel.battery();
  const uint32_t nowUs = micros();
  const auto guide = calibrationCapture.guide(nowUs);
  if (sleepPending) {
    snprintf(lines[0], sizeof(lines[0]), "Going to sleep");
    snprintf(lines[1], sizeof(lines[1]), "Press D12 to wake");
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
  } else if (panelPage == PanelPage::Battery) {
    renderBatteryPage(text);
  } else if (panelPage == PanelPage::Acceleration || panelPage == PanelPage::Gyroscope) {
    renderImuVectorPage(text, panelPage == PanelPage::Gyroscope);
  } else if (panelPage == PanelPage::Magnetometer) {
    renderMagneticPage(text, nowUs);
  } else {
    const bool ahrsExpected = measurementRunning && modeHasAhrs(settings.mode);
    const bool barometerExpected = measurementRunning && modeHasBarometer(settings.mode);
    const char *run = measurementRunning || gnss.requestedOn() ? "RUN" : "STOP";
    if (battery.valid) {
      snprintf(lines[0], sizeof(lines[0]), "m%u %-4s  BAT %3.0f%%",
               static_cast<unsigned>(settings.mode), run, battery.percent);
    } else {
      snprintf(lines[0], sizeof(lines[0]), "m%u %-4s  BAT --", static_cast<unsigned>(settings.mode), run);
    }
    snprintf(lines[1], sizeof(lines[1]), "IMU %-4s MAG %-4s",
             panelSensorState(ahrsExpected, acquisition.isReady(), imuHealth),
             panelSensorState(ahrsExpected, acquisition.isReady(), magHealth));
    snprintf(lines[2], sizeof(lines[2]), "BMP %-4s GNSS %s",
             panelSensorState(barometerExpected, acquisition.isBarometerReady(), baroHealth),
             panelGnssState(gnss.status(), now));
    if (battery.valid && battery.percent < kLowBatteryPercent) {
      snprintf(lines[3], sizeof(lines[3]), "LOW BATTERY");
    } else {
      snprintf(lines[3], sizeof(lines[3]), "BLE %s",
               bleSubscribed ? "LINK" : bleOn ? "READY" : "OFF");
    }
  }
  panel.show(text);
}

// Leave room for a bounded panel operation before the next IMU sample.
// Allow the panel to report faults even when fresh IMU samples stop arriving.
bool panelHasBusWindow(uint32_t now, uint32_t budgetUs) {
  if (sleepPending || !acquisition.isReady() || now - imuHealth.lastSampleMs >= kMinimumSampleTimeoutMs) return true;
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
  if (panel.hasDisplay() && (panelTextDirty || sleepPrompt != panelSleepPrompt ||
                             now - panelRefreshMs >= kPanelRefreshMs)) {
    refreshPanelText(now, sleepPrompt);
    panelSleepPrompt = sleepPrompt;
    panelRefreshMs = now;
    panelTextDirty = false;
    if (!panelHasBusWindow(now, budgetUs)) return;
  }
  const bool hadDisplay = panel.hasDisplay();
  panel.service(now, !sleepPending, useShortPanelTimeout(), !sleepPending);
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

void requestSleep() {
  if (!gnss.requestPower(false)) {
    LOGE("Sleep cancelled. GNSS shutdown request failed.");
    return;
  }
  sleepPending = true;
  panelTextDirty = true;
  sleepRequestedMs = millis();
  reportingBeforeSleep = dataReporting;
  dataReporting = false;
  if (bleOn || bleChangePending) scheduleBleChange(CommandSource::Usb);
  constexpr char message[] = "# Entering deep sleep. Press D12 to wake.\n";
  usbOutput.push(message, sizeof(message) - 1);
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
    if (buttonChangedMs - buttonPressedMs >= kSleepHoldMs) requestSleep();
    else panelPage = static_cast<PanelPage>((static_cast<unsigned>(panelPage) + 1) %
                                           static_cast<unsigned>(PanelPage::Count));
  }
}

// D12 wakes on a low level. D10 stays actively low under RTC hold regardless
// of the state of the digital GPIO controller during deep sleep.
bool armDeepSleepPins() {
  return rtc_gpio_init(kRtcButton) == ESP_OK &&
         rtc_gpio_set_direction(kRtcButton, RTC_GPIO_MODE_INPUT_ONLY) == ESP_OK &&
         rtc_gpio_pullup_en(kRtcButton) == ESP_OK &&
         rtc_gpio_pulldown_dis(kRtcButton) == ESP_OK &&
         esp_sleep_enable_ext0_wakeup(kRtcButton, 0) == ESP_OK &&
         rtc_gpio_init(kRtcGnssEnable) == ESP_OK &&
         rtc_gpio_set_level(kRtcGnssEnable, 0) == ESP_OK &&
         rtc_gpio_set_direction(kRtcGnssEnable, RTC_GPIO_MODE_OUTPUT_ONLY) == ESP_OK &&
         rtc_gpio_hold_en(kRtcGnssEnable) == ESP_OK;
}

void cancelSleep(const char *message) {
  sleepPending = false;
  panelTextDirty = true;
  dataReporting = reportingBeforeSleep;
  if (settings.links.bleEnabled && !bleOn) scheduleBleChange(CommandSource::Usb);
  LOGE("Sleep cancelled. %s", message);
}

void serviceSleepShutdown() {
  if (!sleepPending) return;
  const uint32_t elapsed = millis() - sleepRequestedMs;
  if (!gnss.powerIsOff()) {
    if (elapsed >= kGnssSleepTimeoutMs) cancelSleep("GNSS shutdown timed out.");
    return;
  }
  if (bleOn || bleChangePending || buttonPressed || buttonRawPressed || elapsed < kSleepNoticeMs) return;

  const bool armed = armDeepSleepPins();
  bool buttonHeld = armed && rtc_gpio_get_level(kRtcButton) == 0;
  if (armed && !buttonHeld) {
    panel.setDisplayPower(false);
    buttonHeld = rtc_gpio_get_level(kRtcButton) == 0;
    // This only returns if sleep is rejected.
    if (!buttonHeld) esp_deep_sleep_try_to_start();
  }
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
  restoreAwakePins();
  panel.setDisplayPower(true);
  if (!buttonHeld) cancelSleep("Could not enter deep sleep.");
}

// Give the operator time to open USB Serial before sensor initialization.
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

// Start sensors immediately by default and retain the setup result for late USB or BLE clients.
void setup() {
  restoreAwakePins();
  buttonRawPressed = buttonPressed = digitalRead(Board::kWakeButton) == LOW;
  ignoreButtonRelease = buttonPressed;
  buttonChangedMs = millis();

  Settings saved;
  const SettingsRead status = readSettings(saved);
  Serial.begin(status == SettingsRead::Loaded ? saved.hostSerialBaud : settings.hostSerialBaud);
  logSetOutput(firmwareDiagnostics);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  serialTrigger(kSerialTriggerSeconds);
  constexpr char banner[] = "# MediBrick Activity v2 firmware. Send ? for help.\n";
  usbOutput.push(banner, sizeof(banner) - 1);
  bootReport.wokeFromButton = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0;
  if (bootReport.wokeFromButton) {
    constexpr char wake[] = "# Woke from D12. GNSS is off.\n";
    usbOutput.push(wake, sizeof(wake) - 1);
  }
  // Start the shared bus for the optional panel even in a stopped or GNSS-only mode.
  const uint32_t bootClockHz = i2cClockHz(status == SettingsRead::Loaded ? saved : settings);
  acquisition.setBusClock(Wire, bootClockHz);
  if (acquisition.startBus(Wire)) panel.begin(bootClockHz);
  commandReply.clear();
  if (status == SettingsRead::Loaded) {
    const bool applied = applyProfile(saved, commandReply, CommandSource::Usb, &bootReport.rejectedProfile, true);
    bootReport.profileSource = applied ? "saved profile" : "defaults after saved sensor profile failed";
    if (applied) LOGI("Loaded saved settings.");
  } else {
    if (status == SettingsRead::Invalid) {
      bootReport.profileSource = "defaults after invalid saved settings";
    }
    measurementRunning = settings.autostart && modeHasAhrs(settings.mode);
    applyLocalMeasurement(commandReply, true);
    logSetLevel(settings.links.logLevel);
  }
  serviceBleChange();
  bootReport.profile = settings;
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
  if (measurementRunning && modeHasAhrs(settings.mode) && !fusionReady) {
    if (bootReport.motionSetup.operation) {
      LOGE("AHRS unavailable at %s (status %d).", bootReport.motionSetup.operation, bootReport.motionSetup.status);
    } else {
      LOGE("Fusion initialization failed.");
    }
  }
  if (bootReport.barometerSetup.operation) {
    LOGW("BMP581 unavailable at %s (status %d).",
         bootReport.barometerSetup.operation, bootReport.barometerSetup.status);
  }
  commandReply.clear();
  printBootReport(commandReply);
  commandReply.enqueue(usbOutput);
  serviceSensorDiagnostics();
  serviceActivityPanel();
}

// Service sensors first. Each link drains independently of the other.
void loop() {
  serviceSleepButton();
  refreshBleSession();
  const uint32_t imuStartUs = micros();
  const bool paired = acquisition.service();
  const uint32_t imuElapsedUs = micros() - imuStartUs;
  if (paired) calibrationCapture.record(acquisition);
  const bool updated = paired && fusionReady && updateFusion();
  const uint32_t barometerStartUs = micros();
  acquisition.serviceBarometer();
  const uint32_t acquisitionUs = imuElapsedUs + (micros() - barometerStartUs);
  if (acquisitionUs > maxAcquisitionUs) maxAcquisitionUs = acquisitionUs;
  serviceSensorDiagnostics();
  serviceActivityPanel();
  if (updated && (usbDataEnabled() || bleDataEnabled()) &&
      acquisition.stats().imuSamples % settings.links.decimation == 0) {
    queueSensorOutput(acquisition.magneticAt(acquisition.lastImuSample().timestampUs), fusionMoving);
  }
  serviceGnssOutput();
  if (!rebootPending && !sleepPending && !calibrationCapture.exporting()) {
    serviceCommands(Serial, usbReader, usbOutput, CommandSource::Usb);
  }
  if (!rebootPending && !sleepPending && bleSubscribed && !bleChangePending &&
      bleSessionChanges.load() == handledBleSessionChanges) {
    serviceCommands(ble, bleReader, bleOutput, CommandSource::Ble);
  }
  const bool measuring = measurementRunning || gnss.requestedOn();
  serviceHeaders(usbOutput, measuring && usbDataEnabled(), usbHeaderSent);
  serviceHeaders(bleOutput, measuring && bleDataEnabled(), bleHeaderSent);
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
  if (rebootPending && !bleOn && !bleChangePending && millis() - rebootRequestedMs >= 250 && gnss.powerIsOff()) {
    ESP.restart();
  }
}
