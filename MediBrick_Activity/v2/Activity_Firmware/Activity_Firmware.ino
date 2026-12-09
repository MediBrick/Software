/*
 * MediBrick Activity v2 firmware for the Adafruit Feather ESP32-S3.
 * Follows Stethoscope_Firmware's setup/loop structure and USB command conventions.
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
#include <esp_sleep.h>
#include <cfloat>
#include <cmath>

#include "../ActivityBrickV2Board.h"
#include "ActivityPanel.h"
#include "GnssReceiver.h"
#include "SensorAcquisition.h"

namespace Board = ActivityBrickV2;
namespace GnssBoard = Board::Gnss;

struct BarometerReadout {
  double absoluteMbar;
  double pressureMbar;
  double altitudeM;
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

// The default calibration is identity. Enter measured coefficients in native sensor axes.
const SensorCalibration kSensorCalibration{};
// Still (not moving) Settings
constexpr uint32_t kMaxMagAgePeriods = 2; // Accept magnetic readings up to two BMM350 periods old.
constexpr uint32_t kStillTimeUs = 250000; // Stay within both thresholds for 250 ms before declaring stillness.
constexpr float    kStillGyroDps = 3.0f;  // Angular rate magnitude threshold in degrees per second.
constexpr float    kStillAccelG = 0.06f;  // Acceleration magnitude threshold after removing gravity, in g.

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
enum class MeasurementMode : uint8_t { Off, Ahrs, AhrsBarometer, Gnss, All };

// Persist one versioned record for sensor, link, and measurement settings.
struct Settings {
  uint8_t version = 4;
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
  uint8_t reserved[2]{}; // Keep the saved byte layout independent of compiler padding.
  uint32_t hostSerialBaud = kDefaultSerialBaud;
};

constexpr Settings kDefaultSettings{};
constexpr char kSettingsNamespace[] = "ActivityV2";
constexpr char kSettingsKey[] = "sensors";
constexpr uint16_t kGyroRanges[] = {125, 250, 500, 1000, 2000};
constexpr size_t kV1SettingsBytes = 12;
constexpr size_t kV2SettingsBytes = 43;
constexpr size_t kV3SettingsBytes = 45;
static_assert(offsetof(Settings, links) == kV1SettingsBytes &&
              offsetof(Settings, mode) == kV2SettingsBytes &&
              offsetof(Settings, fastI2c) == kV3SettingsBytes &&
              offsetof(Settings, hostSerialBaud) == 48 && sizeof(Settings) == 52,
              "Update the NVS schema when the settings layout changes.");

enum class SettingsRead { Loaded, Missing, Invalid };

const char *measurementModeName(MeasurementMode mode);
const char *measurementModeName(MeasurementMode mode) {
  static constexpr const char *names[] = {"Off", "AHRS", "AHRS + Barometer", "GNSS", "AHRS + Barometer + GNSS"};
  return names[static_cast<uint8_t>(mode)];
}

bool modeHasAhrs(MeasurementMode mode);
bool modeHasAhrs(MeasurementMode mode) {
  return mode == MeasurementMode::Ahrs || mode == MeasurementMode::AhrsBarometer || mode == MeasurementMode::All;
}

bool modeHasBarometer(MeasurementMode mode);
bool modeHasBarometer(MeasurementMode mode) {
  return mode == MeasurementMode::AhrsBarometer || mode == MeasurementMode::All;
}

bool modeHasGnss(MeasurementMode mode);
bool modeHasGnss(MeasurementMode mode) {
  return mode == MeasurementMode::Gnss || mode == MeasurementMode::All;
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

// Keep both IMU channels active for paired Fusion input. Check the low-power
// averaging limit and reject BMM350 combinations Bosch would silently reduce.
bool validSettings(const Settings &s) {
  if (s.version != kDefaultSettings.version ||
      s.mode > MeasurementMode::All || s.autostart > 1 ||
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
      !validBleName(s.links.bleName)) return false;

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
  if ((length != sizeof(stored) && length != kV1SettingsBytes && length != kV2SettingsBytes &&
       length != kV3SettingsBytes) ||
      prefs.getBytes(kSettingsKey, &stored, length) != length) return SettingsRead::Invalid;
  const uint8_t recordVersion = length == kV1SettingsBytes ? 1 : length == kV2SettingsBytes ? 2 :
                                length == kV3SettingsBytes ? 3 : kDefaultSettings.version;
  if (stored.version != recordVersion) return SettingsRead::Invalid;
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
Settings settings = kDefaultSettings;
UUtzinger_Fusion fusion;
bool measurementRunning = false;
bool fusionReady = false;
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
    "| Pl: load NVS settings                  | m1: AHRS                               |",
    "| Pd: print NVS settings                 | m2: AHRS + Barometer                   |",
    "| Pc: clear NVS settings                 | m3: GNSS                               |",
    "| Pr, Pr1: default configuration         | m4: AHRS + Barometer + GNSS            |",
    "|========================================|========================================|",
    "| ENGINEERING: BMI323 IMU                | ENGINEERING: BMM350 MAGNETOMETER       |",
    "|----------------------------------------|----------------------------------------|",
    "| R<Hz> (Ir<Hz>): paired output rate     | Mr<Hz>,<avg>: rate and averaging       |",
    "|   25, 50, 100, 200, 400 Hz             |   1.5625 to 400 Hz in powers of two    |",
    "| Ia<g>,<avg>,<mode>,<bw>: accel         |   avg: 1, 2, 4, 8                      |",
    "|   range: 2, 4, 8, 16 g                 |   400/200/100 Hz: max avg 1/2/4        |",
    "| Ig<dps>,<avg>,<mode>,<bw>: gyro        |                                        |",
    "|   range: 125, 250, 500, 1000, 2000 dps |                                        |",
    "| avg: powers of two, 1 to 64            |                                        |",
    "| mode: 3 low, 4 normal, 7 high          |                                        |",
    "|   low power: rate x avg < 6400         |                                        |",
    "| bw: 2 = ODR/2, 4 = ODR/4               |                                        |",
    "|========================================|========================================|",
    "| ENGINEERING: BMP581 BAROMETER          | ENGINEERING: MAX-M10S GNSS             |",
    "|----------------------------------------|----------------------------------------|",
    "| Q: show pressure, altitude, temp       | G: GNSS power, fix, and data age       |",
    "| Qz: zero pressure and altitude         | G1 / G0: GNSS power on / off           |",
    "| Qa: return to absolute readings        | UART1 at 9600 baud, NAV-PVT at 1 Hz    |",
    "| Qp<mbar>: set sea-level reference      | GNSS power defaults to off             |",
    "|========================================|========================================|",
    "| ENGINEERING: LINKS AND LOG             | ENGINEERING: BLUETOOTH SERIAL          |",
    "|----------------------------------------|----------------------------------------|",
    "| zS / zs: USB telemetry on / off        | Lb / LB: BLE stop / start              |",
    "| s: show nominal USB row rate           | Ln<name>: BLE name                     |",
    "| La<n>: output decimation               | Lm<0-3>: BLE link mode                 |",
    "| Ls<baud>: host UART rate at boot       | Lt<dBm> / Lta: BLE power / auto        |",
    "| l<0-5>: log level, debug to none       | Lbs: BLE library status                |",
    "| Li / LI: I2C 100 / 400 kHz             | Lm0 Fast, Lm1 LowPower                 |",
    "|                                        | Lm2 LongRange, Lm3 Balanced            |",
    "===================================================================================",
    "| Save settings with Ps to restore them at boot.                                  |",
};

// Include the title, its two borders, and CRLF on each line.
constexpr size_t kUsbReplyBytes = (sizeof(kHelpRows) / sizeof(kHelpRows[0]) + 3) * (sizeof(kHelpBorder) + 1);
constexpr size_t kUsbQueueBytes = 8192;
constexpr size_t kUsbRowBytes = 384;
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
    "# time_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,mag_time_us,mx_ut,my_ut,mz_ut,"
    "mag_present,roll_deg,pitch_deg,yaw_deg,moving,startup,mag_used,an_mps2,ae_mps2,ad_mps2,"
    "baro_time_us,baro_present,pressure_abs_mbar,pressure_mbar,altitude_m,baro_temp_c,baro_zeroed";
constexpr char kUsbGnssHeader[] =
    "# GNSS_FIELDS,rx_us,fix_valid,fix_type,satellites,utc,lat_deg,lon_deg,msl_m,speed_mps,hacc_m,vacc_m";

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
  const size_t sensorLength = sizeof(kUsbCsvHeader) - 1;
  const size_t gnssLength = sizeof(kUsbGnssHeader) - 1;
  if (outputRoom(queue) < kUsbReplyBytes + sensorLength + gnssLength + 2) return;
  queue.push(kUsbCsvHeader, sensorLength);
  queue.push('\n');
  queue.push(kUsbGnssHeader, gnssLength);
  queue.push('\n');
  sent = true;
}

// Queue one snapshot after Fusion updates. A full queue drops the entire newest row.
// The magnetometer columns carry the time-matched field, even if Fusion rejects it.
void queueSensorOutput(const UUtzinger_Fusion::MagneticSample *magnetic, bool moving) {
  const auto &sample = acquisition.lastImuSample();
  const auto &accel = sample.accelG.axis;
  const auto &gyro = sample.gyroDps.axis;
  const FusionVector field = magnetic ? magnetic->field : FUSION_VECTOR_ZERO;
  const auto angles = fusion.eulerDegrees().angle;
  const auto &linear = fusion.motion().state().earthAccelerationMps2.axis;
  const bool magUsed = fusion.hasFreshMagnetometer() && !fusion.diagnostics().magnetometerIgnored;
  const auto *baro = acquisition.recentBarometer();
  const auto pressure = baro ? barometerReadout(baro->pressurePa) : BarometerReadout{};
  char row[kUsbRowBytes];
  const int length = snprintf(
      row, sizeof(row),
      "%lu,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%lu,%.3f,%.3f,%.3f,%u,"
      "%.3f,%.3f,%.3f,%u,%u,%u,%.5f,%.5f,%.5f,%lu,%u,%.3f,%.3f,%.2f,%.2f,%u\n",
      static_cast<unsigned long>(sample.timestampUs), accel.x, accel.y, accel.z, gyro.x, gyro.y, gyro.z,
      magnetic ? static_cast<unsigned long>(magnetic->timestampUs) : 0UL,
      field.axis.x, field.axis.y, field.axis.z, static_cast<unsigned>(magnetic != nullptr),
      angles.roll, angles.pitch, angles.yaw, static_cast<unsigned>(moving),
      static_cast<unsigned>(fusion.flags().startup), static_cast<unsigned>(magUsed),
      linear.x, linear.y, linear.z, baro ? static_cast<unsigned long>(baro->timestampUs) : 0UL,
      static_cast<unsigned>(baro != nullptr), pressure.absoluteMbar, pressure.pressureMbar,
      pressure.altitudeM, baro ? baro->temperatureC : 0.0, static_cast<unsigned>(zeroPressureMbar > 0));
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

// GNSS records are independent of IMU rows. Keep position fields empty until
// there is a valid fix, and leave UTC empty until the receiver validates it.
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

  const auto &pvt = status.pvt;
  const bool fix = GnssReceiver::validPosition(pvt);
  char utc[32];
  formatGnssUtc(pvt, utc, sizeof(utc));
  char position[112] = ",,,,,";
  if (fix) {
    snprintf(position, sizeof(position), "%.7f,%.7f,%.3f,%.3f,%.3f,%.3f", pvt.lat / 1e7,
             pvt.lon / 1e7, pvt.hMSL / 1000.0, pvt.gSpeed / 1000.0, pvt.hAcc / 1000.0, pvt.vAcc / 1000.0);
  }
  char row[192];
  const int length = snprintf(row, sizeof(row), "# GNSS,%lu,%u,%u,%u,%s,%s\n",
                              static_cast<unsigned long>(status.receivedUs), static_cast<unsigned>(fix),
                              static_cast<unsigned>(pvt.fixType), static_cast<unsigned>(pvt.numSV), utc, position);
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
  if (!acquisition.begin(Wire, kSensorCalibration, sampling)) return false;

  UUtzinger_Fusion::Settings config;
  config.sampleRateHz = imuHz;
  config.gyroRangeDps = kGyroRanges[requested.gyroRange];
  config.maxMagAgeUs = sampling.maxMagAgeUs;
  fusionReady = fusion.begin(config);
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
  const FusionVector linearG = FusionVectorAdd(accelG, downInBody);
  if (FusionVectorNormSquared(gyroDps) > kStillGyroDps * kStillGyroDps ||
      FusionVectorNormSquared(linearG) > kStillAccelG * kStillAccelG) {
    lastMovingUs = timeUs;
    moving = true;
  } else if (moving && timeUs - lastMovingUs >= kStillTimeUs) {
    moving = false;
  }
  return moving;
}

// Update attitude and motion once for each fresh paired IMU sample.
bool updateFusion(bool &moving) {
  const auto &sample = acquisition.lastImuSample();
  moving = detectMotion(sample.timestampUs, sample.gyroDps, sample.accelG);
  const auto *magnetic = acquisition.magneticAt(sample.timestampUs);
  const auto result = fusion.update(sample.timestampUs, sample.gyroDps, sample.accelG, moving, magnetic);
  if (result == UUtzinger_Fusion::UpdateResult::ResumedAfterGap) {
    ++fusionGaps;
  } else if (result != UUtzinger_Fusion::UpdateResult::Updated) {
    ++fusionSkipped;
    if (result == UUtzinger_Fusion::UpdateResult::DuplicateTimestamp) ++fusionDuplicateTimestamps;
    else ++fusionInvalidSamples;
  } else if (!fusion.hasFreshMagnetometer()) {
    ++fusionMagMissing;
  }
  return result == UUtzinger_Fusion::UpdateResult::Updated;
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
  if (!details || !gnss.requestedOn()) return;
  if (status.versionKnown) {
    output.printf("# Receiver firmware %u.%02u\n", static_cast<unsigned>(status.firmwareMajor),
                  static_cast<unsigned>(status.firmwareMinor));
  }
  if (status.havePvt) {
    output.printf("# NAV-PVT age %lu ms\n", static_cast<unsigned long>(age));
  }
  if (!fresh) return;
  const auto &pvt = status.pvt;
  output.printf("# Fix type %u, %u satellites used\n", static_cast<unsigned>(pvt.fixType),
                static_cast<unsigned>(pvt.numSV));
  char utc[32];
  formatGnssUtc(pvt, utc, sizeof(utc));
  if (utc[0] != '\0') output.printf("# UTC %s\n", utc);
  if (fix) {
    output.printf("# Lat %.7f deg, lon %.7f deg, MSL %.3f m, speed %.3f m/s, hAcc %.3f m, vAcc %.3f m\n",
                  pvt.lat / 1e7, pvt.lon / 1e7, pvt.hMSL / 1000.0, pvt.gSpeed / 1000.0,
                  pvt.hAcc / 1000.0, pvt.vAcc / 1000.0);
  }
}

void handleGnssCommand(const char *command, Print &output) {
  if (strcmp(command, "G") == 0) {
    printGnssStatus(output, true);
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
    output.println("# Use G for status, G1 for on or G0 for off.");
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
        value > static_cast<uint8_t>(MeasurementMode::All) || std::floor(value) != value) {
      output.println("# Use m0 off, m1 AHRS, m2 AHRS + barometer, m3 GNSS, or m4 all.");
      return;
    }
    mode = static_cast<MeasurementMode>(static_cast<uint8_t>(value));
  }

  const bool active = measurementRunning || gnss.requestedOn();
  const bool start = selecting ? mode != MeasurementMode::Off : action == '>' || (action == '.' && !active);
  if (start && mode == MeasurementMode::Off) {
    output.println("# Nothing to start in m0. Select m1, m2, m3, or m4.");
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

// Report the retained boot result and the live state of each subsystem.
void printSystemInfo(Print &output) {
  output.printf("# MediBrick Activity v2 firmware %s\n", kFirmwareVersion);
  output.printf("# Host %s, uptime %lu s, free heap %lu bytes\n",
                ESP.getChipModel(), millis() / 1000UL, static_cast<unsigned long>(ESP.getFreeHeap()));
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
  output.printf("# Fusion %s, %lu skipped (%lu duplicate, %lu invalid), %lu timing gaps\n",
                !ahrsExpected ? "idle" : !fusionReady ? "unavailable" : fusion.flags().startup ? "converging" : "running",
                static_cast<unsigned long>(fusionSkipped),
                static_cast<unsigned long>(fusionDuplicateTimestamps), static_cast<unsigned long>(fusionInvalidSamples),
                static_cast<unsigned long>(fusionGaps));
  if (fusionReady) {
    const char *magnetic = !fusion.hasFreshMagnetometer() ? "unavailable" :
                           fusion.diagnostics().magnetometerIgnored ? "rejected" : "used";
    output.printf("# Fusion magnetic feedback %s, %lu updates without a fresh field\n", magnetic,
                  static_cast<unsigned long>(fusionMagMissing));
  }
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
bool showBatteryPage = false;
bool panelTextDirty = true;
uint32_t panelRefreshMs = 0;
constexpr uint32_t kPanelRefreshMs = 200;
constexpr float kLowBatteryPercent = 10.0f;

const char *panelSensorState(bool expected, bool ready, const SensorHealth &health);
const char *panelSensorState(bool expected, bool ready, const SensorHealth &health) {
  if (!expected) return "OFF";
  if (!ready || health.fault) return "ERR";
  return health.haveSample ? "RUN" : "WAIT";
}

const char *panelGnssState(uint32_t now) {
  if (!gnss.requestedOn()) return "OFF";
  const auto status = gnss.status();
  using State = GnssReceiver::State;
  if (status.state == State::NoResponse || status.state == State::ConfigError) return "ERR";
  if (status.state != State::Receiving) return "WAIT";
  if (status.havePvt && now - status.receivedMs < GnssReceiver::kPvtTimeoutMs) {
    return GnssReceiver::validPosition(status.pvt) ? "FIX" : "NO FIX";
  }
  return now - status.stateSinceMs >= GnssReceiver::kPvtTimeoutMs ? "ERR" : "WAIT";
}

// Build the 128x32 screen from cached state so drawing never performs sensor reads.
void refreshPanelText(uint32_t now) {
  ActivityPanelText text{};
  auto &lines = text.lines;
  const auto &battery = panel.battery();
  if (sleepPending) {
    snprintf(lines[0], sizeof(lines[0]), "Going to sleep");
    snprintf(lines[1], sizeof(lines[1]), "Press D12 to wake");
  } else if (buttonPressed && buttonRawPressed && !ignoreButtonRelease && now - buttonPressedMs >= kSleepHoldMs) {
    snprintf(lines[0], sizeof(lines[0]), "Release button");
    snprintf(lines[1], sizeof(lines[1]), "to go to sleep");
  } else if (showBatteryPage) {
    snprintf(lines[0], sizeof(lines[0]), "Battery");
    if (battery.valid) {
      snprintf(lines[1], sizeof(lines[1]), "%.0f%%   %.2f V", battery.percent, battery.voltage);
      snprintf(lines[2], sizeof(lines[2]), "%+.1f %%/h", battery.changePerHour);
      snprintf(lines[3], sizeof(lines[3]), "%s", battery.percent < kLowBatteryPercent ? "LOW BATTERY" :
               battery.changePerHour > 0 ? "Charging" : battery.changePerHour < 0 ? "Discharging" : "Steady");
    } else {
      snprintf(lines[1], sizeof(lines[1]), "%s", panel.hasGauge() ? "No valid reading" : "Gauge unavailable");
    }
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
             panelSensorState(barometerExpected, acquisition.isBarometerReady(), baroHealth), panelGnssState(now));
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
  if (rebootPending || (!panel.hasDisplay() && !panel.hasGauge())) return;
  const uint32_t now = millis();
  const bool fastBus = settings.fastI2c && acquisition.isBusClockConfirmed();
  const uint32_t budgetUs = fastBus ? ActivityPanel::kFastServiceBudgetUs : ActivityPanel::kStandardServiceBudgetUs;
  if (!panelHasBusWindow(now, budgetUs)) return;
  if (panel.hasDisplay() && (panelTextDirty || now - panelRefreshMs >= kPanelRefreshMs)) {
    refreshPanelText(now);
    panelRefreshMs = now;
    panelTextDirty = false;
    if (!panelHasBusWindow(now, budgetUs)) return;
  }
  panel.service(now, !sleepPending, fastBus);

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
    else showBatteryPage = !showBatteryPage;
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
  bool moving = false;
  const uint32_t imuStartUs = micros();
  const bool paired = acquisition.service();
  const uint32_t imuElapsedUs = micros() - imuStartUs;
  const bool updated = paired && fusionReady && updateFusion(moving);
  const uint32_t barometerStartUs = micros();
  acquisition.serviceBarometer();
  const uint32_t acquisitionUs = imuElapsedUs + (micros() - barometerStartUs);
  if (acquisitionUs > maxAcquisitionUs) maxAcquisitionUs = acquisitionUs;
  serviceSensorDiagnostics();
  serviceActivityPanel();
  if (updated && (usbDataEnabled() || bleDataEnabled()) &&
      acquisition.stats().imuSamples % settings.links.decimation == 0) {
    queueSensorOutput(acquisition.magneticAt(acquisition.lastImuSample().timestampUs), moving);
  }
  serviceGnssOutput();
  if (!rebootPending && !sleepPending) serviceCommands(Serial, usbReader, usbOutput, CommandSource::Usb);
  if (!rebootPending && !sleepPending && bleSubscribed && !bleChangePending &&
      bleSessionChanges.load() == handledBleSessionChanges) {
    serviceCommands(ble, bleReader, bleOutput, CommandSource::Ble);
  }
  const bool measuring = measurementRunning || gnss.requestedOn();
  serviceHeaders(usbOutput, measuring && usbDataEnabled(), usbHeaderSent);
  serviceHeaders(bleOutput, measuring && bleDataEnabled(), bleHeaderSent);
  firmwareDiagnostics.drain();
  bleDiagnostics.drain();
  drainUsbOutput();
  drainBleOutput();
  checkBleProgress();
  serviceBleChange();
  serviceSleepShutdown();
  if (rebootPending && !bleOn && !bleChangePending && millis() - rebootRequestedMs >= 250 && gnss.powerIsOff()) {
    ESP.restart();
  }
}
