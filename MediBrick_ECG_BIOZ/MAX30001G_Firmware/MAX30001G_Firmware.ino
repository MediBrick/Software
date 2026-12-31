/******************************************************************************************************/
// MAX30001G Interactive Program
//
// Allows user to experiment with ECG and BIOZ settings for the MAX30001G AFE at runtime through a
// serial terminal command-line interface.
//
// This program demonstrates:
//   - Initialization and configuration of MAX30001G AFE
//   - Switching between operation modes (ECG, BIOZ, combined, calibration, scanning)
//   - Register inspection and modification
//   - Health checks and diagnostics
//   - Real-time data acquisition and display
//   - Testing all library features interactively
//
// Operation Modes:
//   - ECG:         Single-channel ECG acquisition (2-lead or 3-lead)
//   - BIOZ:        Bio-impedance  measurement
//   - ECG+BIOZ:    Simultaneous ECG and BIOZ
//   - ECG Cal:     ECG signal calibration (internal)
//   - BIOZ Cal:    BIOZ signal calibration (internal)
//   - BIOZ Int Cal: Internal impedance calibration with known resistor
//   - BIOZ Ext Cal: External impedance calibration for custom resistors
//   - BIOZ Scan:   Impedance spectroscopy frequency sweep
//
// Command Interface:
//   Type '?' for help menu listing all commands
//   Single-letter commands control operation modes and settings
//   Commands can be followed by numbers to set parameter values
//
// Urs Utzinger, 2026
// OpenAI Codex assisted development
/******************************************************************************************************/

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include "max30001g.h"
#include "logger.h"
#include "RingBuffer.h"
#include <BLESerial.h>
#include <Linereader.h>
#include <atomic>
#include <cerrno>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#if !CONFIG_FREERTOS_SMP && configGENERATE_RUN_TIME_STATS && INCLUDE_xTaskGetIdleTaskHandle && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER
#define ECG_CPU_RUNTIME_STATS
#endif
#include "EcgOutput.h"
#include "EcgPanel.h"
#include "../../Common/PanelPages.h"
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE == 0
#include <USB.h>
#endif


// ESP32 RTC and sleep control (guarded for non-ESP32 IntelliSense)
#if defined(ARDUINO_ARCH_ESP32)
  #include "driver/rtc_io.h"
  #include "esp_sleep.h"
  #include "driver/gpio.h"
#else
  // Minimal stubs to satisfy IntelliSense when not using ESP32 toolchain
  typedef int gpio_num_t;
  static inline void rtc_gpio_init(int) {}
  static inline bool rtc_gpio_is_valid_gpio(int) { return false; }
  static inline void rtc_gpio_set_direction(int, int) {}
  static inline void rtc_gpio_pullup_dis(int) {}
  static inline void rtc_gpio_pulldown_en(int) {}
  static inline void gpio_hold_en(int) {}
  static inline void gpio_hold_dis(int) {}
  static inline void gpio_deep_sleep_hold_en() {}
  static inline void gpio_deep_sleep_hold_dis() {}
  static inline void esp_sleep_enable_ext0_wakeup(int, int) {}
  static inline void esp_deep_sleep_start() {}
  typedef enum {
    ESP_SLEEP_WAKEUP_UNDEFINED = 0,
    ESP_SLEEP_WAKEUP_EXT0,
    ESP_SLEEP_WAKEUP_EXT1,
    ESP_SLEEP_WAKEUP_TIMER,
    ESP_SLEEP_WAKEUP_TOUCHPAD,
    ESP_SLEEP_WAKEUP_ULP
  } esp_sleep_wakeup_cause_t;
  static inline esp_sleep_wakeup_cause_t esp_sleep_get_wakeup_cause() { return ESP_SLEEP_WAKEUP_UNDEFINED; }
  #ifndef GPIO_NUM_9
  #define GPIO_NUM_9 9
  #endif
#endif

/******************************************************************************************************/
// Constants
/******************************************************************************************************/

constexpr char FIRMWARE_VERSION[] = "2.0.1";

// Default Log Level (can be changed at runtime)
// LOG_LEVEL_DEBUG, LOG_LEVEL_INFO, LOG_LEVEL_WARN,
// LOG_LEVEL_ERROR, LOG_LEVEL_CRITICAL, LOG_LEVEL_NONE
#define LOG_LEVEL LOG_LEVEL_INFO

// LED
//////////////////////////////////////////////////////////////////////////////////////////////
constexpr uint8_t  LED_PIN               = LED_BUILTIN;
constexpr uint32_t BLINK_INTERVAL_ON_US  = 200'000U;
constexpr uint32_t BLINK_INTERVAL_OFF_US = 800'000U;

// Button
//////////////////////////////////////////////////////////////////////////////////////////////
constexpr int      BUTTON_PIN            = 9;
constexpr gpio_num_t BUTTON_PIN_GPIO     = GPIO_NUM_9;
constexpr uint32_t BUTTON_DEBOUNCE_US    = 50'000U;
constexpr uint32_t BUTTON_LONG_PRESS_US  = 2'000'000U;

// Battery Indicator
//////////////////////////////////////////////////////////////////////////////////////////////
constexpr float    BATTERY_LOW_PERCENT        = 10.0f;      // low battery warning below this level
constexpr float    BATTERY_SHUTDOWN_VOLT      = 3.30f;
constexpr float    BATTERY_RESTART_VOLT       = 3.50f;
constexpr uint32_t BATTERY_SHUTDOWN_HOLD_MS   = 20000UL;

// Serial Communication
//////////////////////////////////////////////////////////////////////////////////////////////
constexpr unsigned long BAUDRATE         = 2'000'000UL;
const size_t   SERIAL_OUTPUT_BUFFER_SIZE = 4096U;
const size_t   SERIAL_OUTPUT_CHUNK_BYTES = 256U;
const uint32_t LOOP_INTERVAL_US          = 1000U;
#ifndef ECG_VBUS_SENSE_PIN
#define ECG_VBUS_SENSE_PIN -1
#endif
constexpr int kVbusPin = ECG_VBUS_SENSE_PIN;

// BLE Serial
//////////////////////////////////////////////////////////////////////////////////////////////
constexpr uint8_t  BLE_MODE_DEFAULT      = 0U;         // 0 Fast, 1 LowPower, 2 LongRange, 3 Balanced (same order as the library's Mode enum)
constexpr int8_t   BLE_PWR_AUTO          = 127;        // BLE transmit power: the default of the BLE mode
constexpr int8_t   BLE_PWR_MIN           = -24;        // dBm
constexpr int8_t   BLE_PWR_MAX           = 9;          // dBm
constexpr uint32_t BLE_STALL_MS          = 5000UL;     // BLE output buffer half full and nothing sent for this long: the BLE sender is stuck

// Startup, FIFO, and timeout policy
//////////////////////////////////////////////////////////////////////////////////////////////
const uint32_t PLL_STARTUP_SETTLE_MS            = 500U;
const uint32_t PLL_STATUS_CLEAR_MS              = 10U;
const uint32_t SCAN_TIMEOUT_MS                  = 180000U;
const uint32_t ECG_DATA_TIMEOUT_MIN_MS          = 100U;
const uint32_t BIOZ_DATA_TIMEOUT_MIN_MS         = 250U;
const uint8_t  ECG_FIFO_INTERRUPT_THRESHOLD     = 32U;
const uint8_t  BIOZ_FIFO_INTERRUPT_THRESHOLD    = 8U;
const uint8_t  ECG_CAL_FIFO_INTERRUPT_THRESHOLD = 8U;
const uint8_t  BIOZ_IMPEDANCE_FIFO_THRESHOLD    = 1U;
const uint8_t  NO_FIFO_THRESHOLD_OVERRIDE       = 255U;
const uint8_t  ECG_FILTER_AUTO                  = 255U;
const float    ECG_NOTCH_Q_DEFAULT              = 20.0f; // increase for narrower band

// Hardware Pin Connections
//////////////////////////////////////////////////////////////////////////////////////////////
// Adjust these to match your hardware configuration
const uint8_t  AFE_CS_PIN                       = 6;    // SPI chip select
const int      AFE_INT1_PIN                     = 12;   // INTB interrupt pin
const int      AFE_INT2_PIN                     = 13;   // INT2B interrupt pin

// Display
//////////////////////////////////////////////////////////////////////////////////////////////


//////////////////////////////////////////////////////////////////////////////////////////////////////
// Operation Modes
/******************************************************************************************************/
enum OperationMode {
  MODE_IDLE = 0,
  MODE_ECG,
  MODE_BIOZ,
  MODE_ECG_BIOZ,
  MODE_ECG_CAL,
  MODE_BIOZ_CAL,
  MODE_BIOZ_INTERNAL_CAL,
  MODE_BIOZ_EXTERNAL_CAL,
  MODE_BIOZ_SCAN
};

/******************************************************************************************************/
// Global Configuration Variables
/******************************************************************************************************/

// AFE
//////////////////////////////////////////////////////////////////////////////////////////////

bool          measurement_running = false;
bool          data_reporting  = false;  // Continuous data reporting
const uint8_t DATA_OUT_SERIAL = 0x01U;
const uint8_t DATA_OUT_BLE    = 0x02U;
const uint8_t DATA_OUT_ALL    = DATA_OUT_SERIAL | DATA_OUT_BLE;
uint8_t data_output_mask      = DATA_OUT_SERIAL;

// ECG Configuration

// BIOZ Configuration

// BIOZ Scan Configuration

// BIOZ Calibration

// BIOZ signal calibration uses internal VCAL voltage, not drive current.
// Keep this mode raw because Ohm conversion divides by BIOZ current magnitude.
const bool BIOZ_CAL_ROUTE_ECG = false;
const bool BIOZ_CAL_ROUTE_BIOZ = true;
const bool BIOZ_CAL_0P5_MV = true;    // false=0.25mV, true=0.5mV
const uint8_t BIOZ_CAL_FCAL_1HZ = 0b100;
const uint8_t BIOZ_CAL_DUTY_PERCENT = 50;
const uint8_t BIOZ_CAL_AHPF_BYPASS = 6;
const uint8_t BIOZ_CAL_DLPF_BYPASS = 0;
const uint8_t BIOZ_CAL_DHPF_BYPASS = 0;

// External BIOZ scan calibration. Source defaults are conservative; optional
// ESP32 Preferences can persist calibration and scan defaults across reboot.
const float BIOZ_SCAN_CAL_DEFAULT_GLOBAL_K = 1.25065f;
const uint32_t BIOZ_SCAN_CAL_DEFAULT_GLOBAL_K_PPM = 1250650UL;
const uint16_t BIOZ_PREF_SCHEMA_VERSION = 1U;
const char BIOZ_PREF_NAMESPACE[] = "max30001g";

// BLE device name, stored in NVS and applied when BLE starts at boot (Ln<name> command)
// BLE settings, stored in NVS together with the name and applied when BLE starts (Lb, Lm, Lt commands)
bool         ble_on   = false;               // BLE was started (ble_en and begin() succeeded)
uint32_t bleStallRecoveries = 0;
bool bleShutdownIncomplete = false;
bool bleClosingPeer = false;
uint32_t blePeerCloseMs = 0;
bool bleCloseReported = false;
char activeBleName[22]{};
uint8_t activeBleMode = 0;
int8_t activeBlePower = BLE_PWR_AUTO;
const char* lastBleFailure = "none";
std::atomic<bool> bleUnsubscribed{false};
enum class LifecycleAction : uint8_t { None, StartBle, StopBle, RestartBle, Reboot };
LifecycleAction lifecycleAction = LifecycleAction::None;
std::atomic<uint32_t> bleSessionChanges{0};
std::atomic<size_t> bleOldRxBytes{0};
uint32_t handledBleSession = 0;
std::atomic<uint32_t> usbMountGeneration{0};
uint32_t handledUsbMount = 0;
bool usbBusPresent = false;
bool usbSessionSeen = false;
bool usbDetachPending = false;
uint32_t usbDetachAt = 0;

// Program Globals
//////////////////////////////////////////////////////////////////////////////////////////////
struct ModeRuntimePolicy;

// Main Loop Timing
uint32_t      current_time;
uint32_t      sample_count                = 0;
uint32_t      last_blink_us               = 0;       // last LED blink time (microseconds)

uint32_t last_button_change_us = 0;
uint32_t button_pressed_us = 0;

// Heart rate from the latest R-to-R interval, for the display
volatile float    hr_bpm     = NAN;
volatile uint32_t hr_last_ms = 0U;     // 0: no valid heart rate
constexpr uint32_t HR_VALID_MS = 5000U;

//
uint32_t      last_ecg_data_ms            = 0;       // last ECG data received time (milliseconds)
uint32_t      last_bioz_data_ms           = 0;       // last BIOZ data received time (milliseconds)
uint32_t      mode_start_ms               = 0;       // time when the current mode was started (milliseconds)
uint8_t       active_ecg_fifo_threshold   = ECG_FIFO_INTERRUPT_THRESHOLD;
uint8_t       active_bioz_fifo_threshold  = BIOZ_FIFO_INTERRUPT_THRESHOLD;
bool          ecg_timeout_reported        = false;
bool          bioz_timeout_reported       = false;
bool          scan_timeout_reported       = false;
const uint8_t MAX_PENDING_RTOR            = 8U;       // maximum number of pending R-to-R intervals to store for reporting
float         pending_rtor_ms[MAX_PENDING_RTOR];      // array to store pending R-to-R intervals in milliseconds
uint8_t       pending_rtor_count          = 0U;       // number of pending R-to-R intervals stored in the array
uint32_t      rtor_seen_count             = 0UL;      // total number of R-to-R intervals seen since program start
uint32_t      rtor_dropped_count          = 0UL;      // total number of R-to-R intervals dropped due to buffer overflow since program start
extern int    currentLogLevel;

// LED
//////////////////////////////////////////////////////////////////////////////////////////////
bool          led_state                   = LOW;     // current LED state

// Button
//////////////////////////////////////////////////////////////////////////////////////////////
volatile bool button_edge_pending = false;
int           button_raw_state = LOW;
int           button_state = LOW;

// Interrupt function for different states of OLED when button is pressed
void IRAM_ATTR handleButtonPress() {
  button_edge_pending = true;
}

// Serial buffer
//////////////////////////////////////////////////////////////////////////////////////////////
//  output buffer for chunking
//  input buffer for command line input
LinkOutput usbOutput;
LinkOutput bleOutput;
UsbDiagnostics usbDiagnostics(usbOutput);
DisabledDiagnostics bleDiagnostics;
ReplyText commandReply;
Print* replyDestination = nullptr;
int replyLevel = LOG_LEVEL_INFO;
char serial_input_buff[128];
char serial_line_buff[SERIAL_OUTPUT_BUFFER_SIZE];
size_t serial_line_len = 0;
bool serialLineOverflow = false;
uint32_t formatterDrops = 0;
uint32_t ecgSamples = 0, biozSamples = 0, spectrumBins = 0;
uint32_t ecgFifoEvents = 0, biozFifoEvents = 0;
uint32_t ecgServiceFlags = 0, biozServiceFlags = 0, rtorServiceFlags = 0;
uint32_t maxAcquisitionUs = 0;
char bootReport[520]{};

void firmwareText(bool newline, const char* format, ...) {
  va_list args;
  va_start(args, format);
  if (replyDestination) {
    if (replyLevel < 0 || logGetLevel() <= replyLevel) {
      if (newline) logVPrintlnTo(*replyDestination, format, args);
      else logVPrintTo(*replyDestination, format, args);
    }
  } else if (logGetLevel() <= LOG_LEVEL_INFO) {
    if (newline) logVPrintlnTo(usbDiagnostics, format, args);
    else logVPrintTo(usbDiagnostics, format, args);
  }
  va_end(args);
}

void firmwareMessage(int level, const char* label, const char* format, ...) {
  if (logGetLevel() > level) return;
  va_list args;
  va_start(args, format);
  Print& output = replyDestination ? *replyDestination : usbDiagnostics;
  if (replyDestination && replyLevel >= 0) commandReply.setPrefix(nullptr);
  logVPrintLevellnTo(output, label, format, args);
  if (replyDestination && replyLevel >= 0) commandReply.setPrefix("[INFO] ");
  va_end(args);
}

#undef LOG
#undef LOGln
#undef LOGI
#undef LOGW
#undef LOGE
#define LOG(...) firmwareText(false, __VA_ARGS__)
#define LOGln(...) firmwareText(true, __VA_ARGS__)
#define LOGI(...) firmwareMessage(LOG_LEVEL_INFO, "INFO", __VA_ARGS__)
#define LOGW(...) firmwareMessage(LOG_LEVEL_WARN, "WARN", __VA_ARGS__)
#define LOGE(...) firmwareMessage(LOG_LEVEL_ERROR, "ERROR", __VA_ARGS__)

constexpr size_t BLE_NAME_MAX = 21;
struct Settings {
  OperationMode current_mode = MODE_IDLE;
  bool autostart = false;
  uint8_t ecg_speed = 1;
  uint8_t ecg_gain = 2;
  bool ecg_threeleads = true;
  bool ecg_rtor = true;
  uint8_t ecg_lpf = ECG_FILTER_AUTO;
  uint8_t ecg_hpf = ECG_FILTER_AUTO;
  uint8_t ecg_notch = 0U;
  float ecg_notch_q = ECG_NOTCH_Q_DEFAULT;
  uint8_t bioz_speed = 0;
  uint8_t bioz_gain = 1;
  uint8_t bioz_ahpf = 1;
  uint8_t bioz_dlpf = 1;
  uint8_t bioz_dhpf = 0;
  uint32_t bioz_frequency = 8000;
  uint32_t bioz_current = 8000;
  float bioz_phase = 0.0f;
  bool bioz_leadbias = true;
  bool bioz_leadsoffdetect = false;
  bool bioz_fourleads = false;
  uint8_t scan_avg = 8;
  bool scan_fast = false;
  bool scan_fullrange = false;
  bool scan_internal = false;
  BIOZScanPhaseRange scan_phase_range = BIOZ_SCAN_PHASE_FULL;
  BIOZScanAHPFMode scan_ahpf_mode = BIOZ_SCAN_AHPF_DYNAMIC;
  uint8_t scan_fixed_ahpf = 1U;
  uint8_t scan_internal_bist_ahpf = 255U;
  uint8_t scan_settle_samples = 24U;
  uint8_t scan_current_change_settle_samples = 24U;
  int32_t scan_max_current_nA = 96000;
  bool scan_autorange_enable = true;
  bool scan_human_safe = false;
  uint32_t cal_resistance = 1000;
  uint8_t cal_modulation = 0;
  uint8_t cal_mod_freq = 3;
  bool ecg_cal_unipolar = true;
  bool bioz_cal_unipolar = false;
  bool bioz_scan_cal_enabled = false;
  float bioz_scan_cal_global_k = BIOZ_SCAN_CAL_DEFAULT_GLOBAL_K;
  bool ble_en = true;
  uint8_t ble_mode = BLE_MODE_DEFAULT;
  int8_t ble_pwr = BLE_PWR_AUTO;
  uint8_t usbDecimation = 1;
  uint8_t bleDecimation = 1;
  uint32_t usbThroughput = 64000;
  uint32_t bleThroughput = 12000;
  uint32_t hostBaud = BAUDRATE;
  uint32_t i2cClock = 100000;
  uint8_t oledContrast = 0x8f;
  char ble_name[BLE_NAME_MAX + 1] = "BLESerialDevice";
};

Settings settings;
Settings appliedSettings;
struct RadioRollback {
  Settings requested;
  Settings applied;
  bool wasRunning = false;
  bool wasOn = false;
  bool restoreProfile = false;
  bool pending = false;
  uint8_t activeMode = BLE_MODE_DEFAULT;
  int8_t activePower = BLE_PWR_AUTO;
  char activeName[BLE_NAME_MAX + 1]{};

};
RadioRollback radioRollback;

bool afeAvailable = false;
bool afeInitialized = false;
bool validEcgSample = false, validBiozSample = false;
float latestEcg = NAN, latestBioz = NAN;
const char* lastAfeFailure = "none";
const char* lastAfeRecovery = "none";
uint32_t configurationFailures = 0;
uint32_t loopPasses = 0;
uint32_t rateWindowMs = 0;
uint32_t loopRate = 0;
#ifdef ECG_CPU_RUNTIME_STATS
float cpuBusy[configNUMBER_OF_CORES]{};
bool cpuWindowReady = false;
#endif
uint32_t acquisitionFaults = 0;
uint32_t maxAcquisitionGapUs = 0;
uint32_t lastAcquisitionUs = 0;
uint32_t lastEcgTotal = 0, lastBiozTotal = 0, lastLoopTotal = 0;
float observedEcgRate = 0, observedBiozRate = 0;


auto& current_mode = settings.current_mode;
auto& ecg_speed = settings.ecg_speed;
auto& ecg_gain = settings.ecg_gain;
auto& ecg_threeleads = settings.ecg_threeleads;
auto& ecg_rtor = settings.ecg_rtor;
auto& ecg_lpf = settings.ecg_lpf;
auto& ecg_hpf = settings.ecg_hpf;
auto& ecg_notch = settings.ecg_notch;
auto& ecg_notch_q = settings.ecg_notch_q;
auto& bioz_speed = settings.bioz_speed;
auto& bioz_gain = settings.bioz_gain;
auto& bioz_ahpf = settings.bioz_ahpf;
auto& bioz_dlpf = settings.bioz_dlpf;
auto& bioz_dhpf = settings.bioz_dhpf;
auto& bioz_frequency = settings.bioz_frequency;
auto& bioz_current = settings.bioz_current;
auto& bioz_phase = settings.bioz_phase;
auto& bioz_leadbias = settings.bioz_leadbias;
auto& bioz_leadsoffdetect = settings.bioz_leadsoffdetect;
auto& bioz_fourleads = settings.bioz_fourleads;
auto& scan_avg = settings.scan_avg;
auto& scan_fast = settings.scan_fast;
auto& scan_fullrange = settings.scan_fullrange;
auto& scan_internal = settings.scan_internal;
auto& scan_phase_range = settings.scan_phase_range;
auto& scan_ahpf_mode = settings.scan_ahpf_mode;
auto& scan_fixed_ahpf = settings.scan_fixed_ahpf;
auto& scan_internal_bist_ahpf = settings.scan_internal_bist_ahpf;
auto& scan_settle_samples = settings.scan_settle_samples;
auto& scan_current_change_settle_samples = settings.scan_current_change_settle_samples;
auto& scan_max_current_nA = settings.scan_max_current_nA;
auto& scan_autorange_enable = settings.scan_autorange_enable;
auto& scan_human_safe = settings.scan_human_safe;
auto& cal_resistance = settings.cal_resistance;
auto& cal_modulation = settings.cal_modulation;
auto& cal_mod_freq = settings.cal_mod_freq;
auto& ecg_cal_unipolar = settings.ecg_cal_unipolar;
auto& bioz_cal_unipolar = settings.bioz_cal_unipolar;
auto& bioz_scan_cal_enabled = settings.bioz_scan_cal_enabled;
auto& bioz_scan_cal_global_k = settings.bioz_scan_cal_global_k;
auto& ble_en = settings.ble_en;
auto& ble_mode = settings.ble_mode;
auto& ble_pwr = settings.ble_pwr;
auto& ble_name = settings.ble_name;

enum class ProfileState { Missing, Invalid, Legacy, Current };
bool applyConfiguration(const Settings& proposed, bool resume);
void applyPanelSettings();
void requestI2cRecovery();
void printPanelStatus();
void printPowerStatus();
void setDisplayEnabled(bool enable);
bool bleReady();

enum class CommandSource : uint8_t {
  UsbSerial,
  Ble
};

void processCommand(const char* input_buff, CommandSource source);


// Construct after setup has installed the background logger.
MAX30001G& afeDriver() {
  static MAX30001G driver(AFE_CS_PIN, AFE_INT1_PIN, AFE_INT2_PIN);
  return driver;
}
#define afe (afeDriver())

void installAfeCounters() {
  afe.setInterruptAggregateCallback([](MAX30001G*, uint32_t flags, void*) {
    if (flags & MAX30001_STATUS_EINT) ++ecgServiceFlags;
    if (flags & MAX30001_STATUS_BINT) ++biozServiceFlags;
    if (flags & MAX30001_STATUS_RRINT) ++rtorServiceFlags;
    if (flags & MAX30001_STATUS_EOVF) ++ecgFifoEvents;
    if (flags & MAX30001_STATUS_BOVF) ++biozFifoEvents;
  }, nullptr, MAX30001_STATUS_EOVF | MAX30001_STATUS_BOVF |
              MAX30001_STATUS_EINT | MAX30001_STATUS_BINT | MAX30001_STATUS_RRINT);
}

bool afeSpiHealthy() { return afe.healthCheck().spi_ok; }

// Notchfilter
//////////////////////////////////////////////////////////////////////////////////////////////
struct ECGNotchFilterState {
  bool enabled;
  float b0;
  float b1;
  float b2;
  float a1;
  float a2;
  float z1;
  float z2;
  float center_hz;
  float sample_rate_hz;
};

ECGNotchFilterState ecg_notch_filter = {false, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

// BLE Serial
//////////////////////////////////////////////////////////////////////////////////////////////
BLESerial     ble;
char          ble_input_buff[128];

// Line Reader for command input
//////////////////////////////////////////////////////////////////////////////////////////////
LineReader<128>         ble_lr;
LineReader<128>         serial_lr;

// Battery Indicator
//////////////////////////////////////////////////////////////////////////////////////////////
bool ignoreWakeRelease = false;
RTC_DATA_ATTR bool lowBatteryWakeLock = false;
RTC_DATA_ATTR uint32_t sleepReportTag = 0;
RTC_DATA_ATTR uint32_t sleepGenReadback = 0;
RTC_DATA_ATTR uint32_t sleepFaults = 0;

/******************************************************************************************************/
// Helper Functions
/******************************************************************************************************/

void dataToSerialBuff();
void serviceAcquisition();
void serialOutUpdate(size_t max_bytes = SERIAL_OUTPUT_CHUNK_BYTES);
void serialOutFlush(uint32_t timeout_ms = 500U);
void printDataOutputSettings();
void bleStart();
void bleStop();
void printLinkStatus(bool bluetooth);
void printHeaders();
void requestStartMeasurement();
void toggleMeasurement();
bool serialBufferWriteChar(char c);
bool serialBufferWrite(const char* text);
bool serialBufferWriteFloat(float value, uint8_t decimals);
bool serialBufferWriteUInt(uint32_t value);
bool serialBufferWriteLine();
void printHzOrBypass(float hz, uint8_t decimals = 2U);
void printBiozScanCalibrationSettings();
void applyHumanSafeScanPreset();
uint8_t biozScanReliabilityScore(float frequency_hz, float corrected_magnitude_ohm, float phase_deg);
void configureEcgNotchFilter();
float applyEcgNotchFilter(float sample);
const char* ecgNotchLabel();

// ESP
//////////////////////////////////////////////////////////////////////////////////////////////

void printWakeupReason() {
  esp_sleep_wakeup_cause_t wakeup_reason;

  wakeup_reason = esp_sleep_get_wakeup_cause();

  switch(wakeup_reason)
  {
    case ESP_SLEEP_WAKEUP_EXT0 : LOGln("Wakeup caused by external signal using RTC_IO"); break;
    case ESP_SLEEP_WAKEUP_EXT1 : LOGln("Wakeup caused by external signal using RTC_CNTL"); break;
    case ESP_SLEEP_WAKEUP_TIMER : LOGln("Wakeup caused by timer"); break;
    case ESP_SLEEP_WAKEUP_TOUCHPAD : LOGln("Wakeup caused by touchpad"); break;
    case ESP_SLEEP_WAKEUP_ULP : LOGln("Wakeup caused by ULP program"); break;
    default : LOGln("Wakeup was not caused by deep sleep: %d", static_cast<int>(wakeup_reason)); break;
  }
}

// AFE
//////////////////////////////////////////////////////////////////////////////////////////////

struct ModeRuntimePolicy {
  bool expect_ecg;
  bool expect_bioz;
  bool bioz_raw;
  bool expect_scan;
  bool warmup_update_before_settle;
  bool synch_after_post_reset;
  uint8_t ecg_fifo_threshold;
  uint8_t bioz_fifo_threshold;
  const char* ecg_label;
  const char* bioz_label;
};

ModeRuntimePolicy getModeRuntimePolicy(OperationMode mode) {
  switch (mode) {
    case MODE_ECG:
      return {true, false, false, false, false, false,
              ECG_FIFO_INTERRUPT_THRESHOLD, BIOZ_FIFO_INTERRUPT_THRESHOLD,
              "ECG [mV]: ", nullptr};
    case MODE_BIOZ:
      return {false, true, false, false, false, false,
              ECG_FIFO_INTERRUPT_THRESHOLD, BIOZ_FIFO_INTERRUPT_THRESHOLD,
              nullptr, "BIOZ [Ohm]: "};
    case MODE_ECG_BIOZ:
      return {true, true, false, false, false, false,
              ECG_FIFO_INTERRUPT_THRESHOLD, BIOZ_FIFO_INTERRUPT_THRESHOLD,
              "ECG [mV]: ", "BIOZ [Ohm]: "};
    case MODE_ECG_CAL:
      return {true, false, false, false, false, false,
              ECG_CAL_FIFO_INTERRUPT_THRESHOLD, BIOZ_FIFO_INTERRUPT_THRESHOLD,
              "ECG_Cal_[mV]: ", nullptr};
    case MODE_BIOZ_CAL:
      return {false, true, true, false, false, false,
              ECG_FIFO_INTERRUPT_THRESHOLD, BIOZ_FIFO_INTERRUPT_THRESHOLD,
              nullptr, "BIOZ_Cal_[raw]: "};
    case MODE_BIOZ_INTERNAL_CAL:
      return {false, true, false, false, false, true,
              ECG_FIFO_INTERRUPT_THRESHOLD, BIOZ_IMPEDANCE_FIFO_THRESHOLD,
              nullptr, "BIOZ [Ohm]: "};
    case MODE_BIOZ_EXTERNAL_CAL:
      return {false, true, false, false, false, true,
              ECG_FIFO_INTERRUPT_THRESHOLD, BIOZ_IMPEDANCE_FIFO_THRESHOLD,
              nullptr, "BIOZ [Ohm]: "};
    case MODE_BIOZ_SCAN:
      return {false, false, false, true, true, false,
              NO_FIFO_THRESHOLD_OVERRIDE, NO_FIFO_THRESHOLD_OVERRIDE,
              nullptr, nullptr};
    case MODE_IDLE:
    default:
      return {false, false, false, false, false, false,
              NO_FIFO_THRESHOLD_OVERRIDE, NO_FIFO_THRESHOLD_OVERRIDE,
              nullptr, nullptr};
  }
}

void applyModeFifoThresholds(const ModeRuntimePolicy& policy) {
  if (policy.ecg_fifo_threshold == NO_FIFO_THRESHOLD_OVERRIDE ||
      policy.bioz_fifo_threshold == NO_FIFO_THRESHOLD_OVERRIDE) {
    active_ecg_fifo_threshold = ECG_FIFO_INTERRUPT_THRESHOLD;
    active_bioz_fifo_threshold = BIOZ_FIFO_INTERRUPT_THRESHOLD;
    return;
  }

  const auto adaptiveEcgFifoThreshold = [](uint8_t speed_selector) -> uint8_t {
    switch (speed_selector) {
      case 0U: return 32U; // ~128 sps, about 250 ms FIFO window
      case 1U: return 16U; // ~256 sps, about 62 ms FIFO window
      case 2U:
      default: return 8U;  // ~512 sps, about 16 ms FIFO window
    }
  };

  active_ecg_fifo_threshold = policy.expect_ecg ? adaptiveEcgFifoThreshold(ecg_speed) : policy.ecg_fifo_threshold;
  active_bioz_fifo_threshold = policy.bioz_fifo_threshold;
  afe.setFIFOInterruptThreshold(active_ecg_fifo_threshold, active_bioz_fifo_threshold);
}

uint32_t computeDataTimeoutMs(float sampling_rate_sps, uint8_t fifo_threshold, uint8_t multiplier, uint32_t minimum_ms) {
  if (sampling_rate_sps <= 0.0f || fifo_threshold == 0U) {
    return minimum_ms;
  }

  const float threshold_period_ms = (1000.0f * static_cast<float>(fifo_threshold)) / sampling_rate_sps;
  const uint32_t computed_ms = static_cast<uint32_t>(threshold_period_ms * static_cast<float>(multiplier));
  return (computed_ms < minimum_ms) ? minimum_ms : computed_ms;
}

void reportErrorStatus(const char* context) {
  afe.readStatusRegisters();
  const uint32_t status_word = status.all & 0x00FFFFFFUL;
  LOGE("%s STATUS=0x%06lX | ECG FIFO=%s overflow=%s | BIOZ FIFO=%s overflow=%s | RTOR=%s | PLL=%s",
       context,
       static_cast<unsigned long>(status_word),
       status.bit.eint ? "ready" : "idle",
       status.bit.eovf ? "yes" : "no",
       status.bit.bint ? "ready" : "idle",
       status.bit.bovf ? "yes" : "no",
       status.bit.rrint ? "ready" : "idle",
       status.bit.pllint ? "unlocked" : "locked");
}

const char* ecgNotchLabel() {
  switch (ecg_notch) {
    case 50U: return "50 Hz";
    case 60U: return "60 Hz";
    default:  return "OFF";
  }
}

void configureEcgNotchFilter() {
  ecg_notch_filter.enabled = false;
  ecg_notch_filter.center_hz = 0.0f;
  ecg_notch_filter.sample_rate_hz = ECG_samplingRate;
  ecg_notch_filter.b0 = 1.0f;
  ecg_notch_filter.b1 = 0.0f;
  ecg_notch_filter.b2 = 0.0f;
  ecg_notch_filter.a1 = 0.0f;
  ecg_notch_filter.a2 = 0.0f;
  // reset Ecg Notch Filter State
  ecg_notch_filter.z1 = 0.0f;
  ecg_notch_filter.z2 = 0.0f;


  if ((ecg_notch != 50U && ecg_notch != 60U) || ECG_samplingRate <= 0.0f) {
    return;
  }

  const float f0 = static_cast<float>(ecg_notch);
  const float nyquist = 0.5f * ECG_samplingRate;
  if (f0 >= nyquist) {
    LOGW("ECG notch %.1f Hz disabled because ECG sampling rate %.2f sps is too low.", f0, ECG_samplingRate);
    return;
  }

  const float q = (ecg_notch_q > 0.0f) ? ecg_notch_q : ECG_NOTCH_Q_DEFAULT;
  const float w0 = 2.0f * PI * f0 / ECG_samplingRate;
  const float alpha = sinf(w0) / (2.0f * q);
  const float cos_w0 = cosf(w0);
  const float a0 = 1.0f + alpha;

  ecg_notch_filter.b0 = 1.0f / a0;
  ecg_notch_filter.b1 = (-2.0f * cos_w0) / a0;
  ecg_notch_filter.b2 = 1.0f / a0;
  ecg_notch_filter.a1 = (-2.0f * cos_w0) / a0;
  ecg_notch_filter.a2 = (1.0f - alpha) / a0;
  ecg_notch_filter.center_hz = f0;
  ecg_notch_filter.enabled = true;
}

float applyEcgNotchFilter(float sample) {
  if (!ecg_notch_filter.enabled) {
    return sample;
  }

  const float y = (ecg_notch_filter.b0 * sample) + ecg_notch_filter.z1;
  ecg_notch_filter.z1 = (ecg_notch_filter.b1 * sample) - (ecg_notch_filter.a1 * y) + ecg_notch_filter.z2;
  ecg_notch_filter.z2 = (ecg_notch_filter.b2 * sample) - (ecg_notch_filter.a2 * y);
  return y;
}

uint8_t biozScanReliabilityScore(float frequency_hz, float corrected_magnitude_ohm, float phase_deg) {

  if (corrected_magnitude_ohm <= 0.0f || frequency_hz <= 0.0f) {
    return 0U;
  }

  // Provisional external-scan validity score from fixture analysis.
  // 3=validated region,
  // 2=near boundary,
  // 1=questionable,
  // 0=outside validated region.
  //
  // Base table:
  //           Frequency (Hz)
  //  Mag      1024 2048 4096 8192 >=18204
  //       <20 1    1    1    1    1
  //   20- 10k 3    3    3    3    3
  //  10k- 33k 3    3    3    3    1
  //  33k- 50k 3    3    3    1    1
  //  50k-100k 2    2    1    1    1
  // 100k-150k 1    0    0    0    0

  uint8_t score = 0U;
  if (corrected_magnitude_ohm < 20.0f) {
    score = 1U;
  } else if (corrected_magnitude_ohm <= 10000.0f) {
    score = 3U;
  } else if (corrected_magnitude_ohm <= 33000.0f) {
    score = (frequency_hz <= 8192.0f) ? 3U : 1U;
  } else if (corrected_magnitude_ohm <= 50000.0f) {
    score = (frequency_hz <= 4096.0f) ? 3U : 1U;
  } else if (corrected_magnitude_ohm <= 100000.0f) {
    score = (frequency_hz <= 2048.0f) ? 2U : 1U;
  } else if (corrected_magnitude_ohm <= 150000.0f) {
    score = (frequency_hz <= 1024.0f) ? 1U : 0U;
  } else {
    score = 0U;
  }

  if (score == 0U) {
    return score;
  }

  const float abs_phase = fabsf(phase_deg);

  // Verification run 20260717_133127 showed that high-frequency resistor stress
  // cases can collapse into a lower measured magnitude bin and look valid if
  // only magnitude/frequency are scored. Downgrade only moderate/high measured
  // impedances; low-ohm RC loads and capacitive loads can legitimately have
  // large phase and should not be rejected by this rule.
  if (corrected_magnitude_ohm >= 5000.0f) {
    if (frequency_hz >= 81920.0f && abs_phase >= 25.0f) {
      if (score > 1U) {
        score = 1U;
      }
    } else if (frequency_hz >= 40960.0f && abs_phase >= 20.0f) {
      if (score > 2U) {
        score = 2U;
      }
    }
  }

  return score;
}

void startMeasurement() {
  LOGI("Measurement starting");

  afe.start();
  measurement_running = true;
  sample_count = 0;

  const ModeRuntimePolicy policy = getModeRuntimePolicy(current_mode);
  if (policy.warmup_update_before_settle) {
    afe.update(current_mode == MODE_BIOZ_CAL);
  }

  // PLL startup and warm-up
  delay(PLL_STARTUP_SETTLE_MS);
  afe.readStatusRegisters(); // Clear startup PLLINT if it latched before PLL settled.
  delay(PLL_STATUS_CLEAR_MS);
  afe.FIFOReset(); // Discard samples collected during PLL warm-up.
  if (policy.synch_after_post_reset) {
    afe.synch();
  }

  // clear DataBuffers
  ECG_data.clear();
  BIOZ_data.clear();
  RTOR_data.clear();
  BIOZ_spectrum.clear();
  pending_rtor_count = 0U;
  hr_last_ms = 0U;

  // reset Runtime Monitoring State
  const uint32_t now = millis();
  last_ecg_data_ms = now;
  last_bioz_data_ms = now;
  mode_start_ms = now;
  validEcgSample = validBiozSample = false;
  lastAcquisitionUs = 0;
  ecg_timeout_reported = false;
  bioz_timeout_reported = false;
  scan_timeout_reported = false;

  // reset Ecg Notch Filter State
  ecg_notch_filter.z1 = 0.0f;
  ecg_notch_filter.z2 = 0.0f;

  // report Pll Status "Startup active"
  afe.readStatusRegisters();
  const uint32_t status_word = status.all & 0x00FFFFFFUL;
  const bool pll_unlocked = ((status_word & MAX30001_STATUS_PLLINT) != 0U);
  if (pll_unlocked) {
    LOGW("%s PLL: UNLOCKED (STATUS=0x%06lX)", "Startup active", static_cast<unsigned long>(status_word));
    LOGW("PLL remains unlocked after startup; check the MAX30001G external clock/oscillator.");
  } else {
    LOGI("%s PLL: OK (STATUS=0x%06lX)", "Startup active", static_cast<unsigned long>(status_word));
  }
}

void stopMeasurement() {
  afe.stop();
  measurement_running = false;
  ecg_timeout_reported = false;
  bioz_timeout_reported = false;
  scan_timeout_reported = false;
  LOGI("Measurement stopped");
}

void requestStartMeasurement() {
  if (current_mode == MODE_IDLE) {
    LOGE("Cannot start - select m1 through m8 first");
    return;
  }
  if (measurement_running) {
    LOGln("Already running");
    return;
  }
  applyConfiguration(settings, true);
}

void toggleMeasurement() {
  if (measurement_running) {
    stopMeasurement();
    return;
  }

  requestStartMeasurement();
}

void printDataOutputSettings() {
  LOG("Continuous data display: ");
  LOG("%s", data_reporting ? "ON" : "OFF");
  LOG(" | USB: ");
  LOG("%s", (data_reporting && (data_output_mask & DATA_OUT_SERIAL)) ? "ON" : "OFF");
  LOG(" | BLE: ");
  LOGln("%s", (data_reporting && (data_output_mask & DATA_OUT_BLE)) ? "ON" : "OFF");
}

void checkDataTimeouts() {
  if (!measurement_running) {
    return;
  }

  const ModeRuntimePolicy policy = getModeRuntimePolicy(current_mode);
  const uint32_t now = millis();

  if (policy.expect_scan && !scan_timeout_reported && ((now - mode_start_ms) >= SCAN_TIMEOUT_MS)) {
    ++acquisitionFaults;
    lastAfeFailure = "BIOZ scan timeout";
    LOGE("BIOZ scan timed out before a spectrum was available.");
    reportErrorStatus("BIOZ scan timeout");
    scan_timeout_reported = true;
    stopMeasurement();
    return;
  }

  const uint32_t bioz_timeout_ms = computeDataTimeoutMs(BIOZ_samplingRate, active_bioz_fifo_threshold, 4U, BIOZ_DATA_TIMEOUT_MIN_MS);
  uint32_t ecg_timeout_ms = computeDataTimeoutMs(ECG_samplingRate, active_ecg_fifo_threshold, 3U, ECG_DATA_TIMEOUT_MIN_MS);
  if (policy.expect_ecg && policy.expect_bioz) {
    ecg_timeout_ms = (bioz_timeout_ms > ecg_timeout_ms) ? bioz_timeout_ms : ecg_timeout_ms;
  }

  const bool ecg_timed_out = policy.expect_ecg && !ecg_timeout_reported &&
                             ((now - last_ecg_data_ms) >= ecg_timeout_ms);
  const bool bioz_timed_out = policy.expect_bioz && !bioz_timeout_reported &&
                              ((now - last_bioz_data_ms) >= bioz_timeout_ms);

  if (!ecg_timed_out && !bioz_timed_out) {
    return;
  }

  if (ecg_timed_out) {
    LOGW("No ECG data after %lu ms; attempting direct FIFO read.",
         static_cast<unsigned long>(ecg_timeout_ms));
    afe.readECG_FIFO(false);
  }

  if (bioz_timed_out) {
    LOGW("No %s data after %lu ms; attempting direct FIFO read.",
         policy.bioz_raw ? "raw BIOZ" : "BIOZ",
         static_cast<unsigned long>(bioz_timeout_ms));
    afe.readBIOZ_FIFO(policy.bioz_raw);
  }

  dataToSerialBuff();

  bool report_failure = false;
  if (ecg_timed_out && ((millis() - last_ecg_data_ms) >= ecg_timeout_ms)) {
    LOGE("No ECG data available after interrupt and direct FIFO reads.");
    ecg_timeout_reported = true;
    report_failure = true;
  }

  if (bioz_timed_out && ((millis() - last_bioz_data_ms) >= bioz_timeout_ms)) {
    LOGE("No %s data available after interrupt and direct FIFO reads.",
         policy.bioz_raw ? "raw BIOZ" : "BIOZ");
    bioz_timeout_reported = true;
    report_failure = true;
  }

  if (report_failure) {
    ++acquisitionFaults;
    lastAfeFailure = "data timeout after direct FIFO retry";
    reportErrorStatus("Acquisition failure");
  }
}

const char* getModeName(OperationMode mode) {
  switch (mode) {
    case MODE_IDLE:               return "Off";
    case MODE_ECG:                return "ECG";
    case MODE_BIOZ:               return "BIOZ";
    case MODE_ECG_BIOZ:           return "ECG+BIOZ";
    case MODE_ECG_CAL:            return "ECG Calibration";
    case MODE_BIOZ_CAL:           return "BIOZ Calibration";
    case MODE_BIOZ_INTERNAL_CAL:  return "BIOZ Internal Cal";
    case MODE_BIOZ_EXTERNAL_CAL:  return "BIOZ External Cal";
    case MODE_BIOZ_SCAN:          return "BIOZ Scan";
    default:                      return "UNKNOWN";
  }
}

const char* getDisplayModeName(OperationMode mode) {
  switch (mode) {
    case MODE_ECG:                return "ECG";
    case MODE_BIOZ:               return "BIOZ";
    case MODE_ECG_BIOZ:           return "ECG&BIOZ";
    case MODE_BIOZ_SCAN:          return "BIOZ Spectroscopy";
    case MODE_ECG_CAL:            return "ECG Calibration";
    case MODE_BIOZ_CAL:           return "BIOZ Calibration";
    case MODE_BIOZ_INTERNAL_CAL:  return "BIOZ Internal Cal";
    case MODE_BIOZ_EXTERNAL_CAL:  return "BIOZ External Cal";
    case MODE_IDLE:               return "Off";
    default:                      return "Unknown";
  }
}

const char* onOffLabel(bool enabled) {
  return enabled ? "ON" : "OFF";
}

const char* calSignalModeLabel(bool unipolar) {
  return unipolar ? "unipolar" : "bipolar";
}

const char* scanPhaseRangeLabel(BIOZScanPhaseRange range) {
  return (range == BIOZ_SCAN_PHASE_REDUCED) ? "reduced(0/45/90/135 deg)" : "full";
}

const char* scanAhpfModeLabel(BIOZScanAHPFMode mode) {
  switch (mode) {
    case BIOZ_SCAN_AHPF_DYNAMIC: return "dynamic";
    case BIOZ_SCAN_AHPF_FIXED: return "fixed";
    case BIOZ_SCAN_AHPF_BYPASS: return "bypass";
    default: return "dynamic";
  }
}

float requestedEcgSamplingRateSps(uint8_t selector) {
  switch (selector) {
    case 0: return 125.0f;
    case 1: return 256.0f;
    case 2: return 512.0f;
    default: return 0.0f;
  }
}

float requestedEcgLpfHz(uint8_t selector) {
  switch (selector) {
    case 1: return 40.0f;
    case 2: return 100.0f;
    case 3: return 150.0f;
    default: return 0.0f;
  }
}

float requestedEcgHpfHz(uint8_t selector) {
  return (selector == 1U) ? 0.5f : 0.0f;
}

uint8_t defaultEcgLpfSelector(OperationMode mode, uint8_t speed) {
  (void)mode;
  switch (speed) {
    case 0U: return 1U;
    case 1U: return 2U;
    case 2U:
    default: return 3U;
  }
}

uint8_t defaultEcgHpfSelector(OperationMode mode) {
  (void)mode;
  return 0U;
}

uint8_t resolvedEcgLpfSelector(OperationMode mode) {
  return (ecg_lpf == ECG_FILTER_AUTO) ? defaultEcgLpfSelector(mode, ecg_speed) : ecg_lpf;
}

uint8_t resolvedEcgHpfSelector(OperationMode mode) {
  return (ecg_hpf == ECG_FILTER_AUTO) ? defaultEcgHpfSelector(mode) : ecg_hpf;
}

void printRequestedEcgFilterSummary(OperationMode mode) {
  LOG("  Requested HPF: ");
  if (ecg_hpf == ECG_FILTER_AUTO) {
    LOG("auto (");
    printHzOrBypass(requestedEcgHpfHz(defaultEcgHpfSelector(mode)), 2U);
    LOG(")");
  } else {
    printHzOrBypass(requestedEcgHpfHz(ecg_hpf), 2U);
  }

  LOG(" | Requested LPF: ");
  if (ecg_lpf == ECG_FILTER_AUTO) {
    LOG("auto (");
    printHzOrBypass(requestedEcgLpfHz(defaultEcgLpfSelector(mode, ecg_speed)), 0U);
    LOG(")");
  } else {
    printHzOrBypass(requestedEcgLpfHz(ecg_lpf), 0U);
  }
  LOG(" | Requested Notch: ");
  LOG("%s", ecgNotchLabel());
  LOG(" (Q=");
  LOG("%.1f", ecg_notch_q);
  LOG(")");
  LOGln("");
}

float requestedBiozSamplingRateSps(uint8_t selector) {
  return (selector == 0U) ? 32.0f : 64.0f;
}

float requestedBiozAhpfHz(uint8_t selector) {
  switch (selector) {
    case 0: return 60.0f;
    case 1: return 150.0f;
    case 2: return 500.0f;
    case 3: return 1000.0f;
    case 4: return 2000.0f;
    case 5: return 4000.0f;
    default: return 0.0f;
  }
}

float requestedBiozDlpfHz(uint8_t selector) {
  switch (selector) {
    case 1: return 4.0f;
    case 2: return 8.0f;
    case 3: return 16.0f;
    default: return 0.0f;
  }
}

float requestedBiozDhpfHz(uint8_t selector) {
  switch (selector) {
    case 1: return 0.05f;
    case 2: return 0.5f;
    default: return 0.0f;
  }
}

float requestedCalibrationModulationFrequencyHz(uint8_t selector) {
  switch (selector) {
    case 1: return 0.0625f;
    case 2: return 0.25f;
    case 3: return 1.0f;
    case 4: return 4.0f;
    default: return 4.0f;
  }
}

float requestedCalibrationModulationOhm(uint32_t resistance, uint8_t modulation) {
  if (modulation == 0U || resistance > 5000U) {
    return 0.0f;
  }

  const uint16_t rnom_thresholds[] = {2500U, 1667U, 1250U, 1000U, 833U, 714U, 625U, 0U};
  const float rmod_table[8][4] = {
    {0.0f, 247.5f, 980.6f, 2960.7f},
    {0.0f,  61.9f, 245.2f,  740.4f},
    {0.0f,  27.5f, 109.0f,  329.1f},
    {0.0f,   0.0f,  61.3f,  185.1f},
    {0.0f,   0.0f,  39.2f,  118.5f},
    {0.0f,   0.0f,  27.2f,   82.3f},
    {0.0f,   0.0f,  20.0f,   60.5f},
    {0.0f,   0.0f,  15.3f,   46.3f}
  };

  uint8_t row = 7U;
  for (uint8_t i = 0U; i < 8U; ++i) {
    if (resistance > rnom_thresholds[i]) {
      row = i;
      break;
    }
  }

  if (modulation > 3U) {
    modulation = 3U;
  }
  return rmod_table[row][modulation];
}

const char* scanAhpfOverrideLabel(uint8_t selector) {
  switch (selector) {
    case 255U: return "dynamic";
    case 0U: return "60 Hz";
    case 1U: return "150 Hz";
    case 2U: return "500 Hz";
    case 3U: return "1 kHz";
    case 4U: return "2 kHz";
    case 5U: return "4 kHz";
    case 6U:
    case 7U: return "bypass";
    default: return "unknown";
  }
}

// AFE Status Reporting
//////////////////////////////////////////////////////////////////////////////////////////////

void printHzOrBypass(float hz, uint8_t decimals) {
  if (hz <= 0.0f) {
    LOG("bypass");
  } else {
    LOG("%.*f", decimals, hz);
    LOG(" Hz");
  }
}

void printAppliedBiozSummary() {
  LOG("  Applied BIOZ: ");
  LOG("%.1f", BIOZ_samplingRate);
  LOG(" sps, ");
  LOG("%d", BIOZ_gain);
  LOG(" V/V, AHPF ");
  printHzOrBypass(BIOZ_ahpf, 0U);
  LOG(", DLPF ");
  printHzOrBypass(BIOZ_dlpf, 2U);
  LOG(", DHPF ");
  printHzOrBypass(BIOZ_dhpf, 2U);
  LOG(", ");
  LOG("%.1f", BIOZ_frequency);
  LOG(" Hz, ");
  LOG("%d", BIOZ_cgmag);
  LOG(" nA, ");
  LOG("%.2f", BIOZ_phase);
  LOGln(" deg");
}

void printAppliedBiozSignalCalibrationSummary() {
  LOG("  Applied BIOZ Cal: ");
  LOG("%.1f", BIOZ_samplingRate);
  LOG(" sps, ");
  LOG("%d", BIOZ_gain);
  LOG(" V/V, VCAL ");
  LOG("%s", calSignalModeLabel(bioz_cal_unipolar));
  LOG(", ");
  LOG("%s", BIOZ_CAL_0P5_MV ? "0.5 mV" : "0.25 mV");
  LOG(", ");
  LOG("%.4f", CAL_fcal);
  LOG(" Hz, ");
  LOG("%s", BIOZ_CAL_DUTY_PERCENT == 50 ? "50% duty" : "custom duty");
  LOG(", AHPF ");
  printHzOrBypass(BIOZ_ahpf, 0U);
  LOG(", DLPF ");
  printHzOrBypass(BIOZ_dlpf, 2U);
  LOG(", DHPF ");
  printHzOrBypass(BIOZ_dhpf, 2U);
  LOGln(", current generator OFF");
}

void printAppliedEcgSignalCalibrationSummary() {
  LOG("  Applied ECG Cal: ");
  LOG("%.1f", ECG_samplingRate);
  LOG(" sps, ");
  LOG("%d", ECG_gain);
  LOG(" V/V, VCAL ");
  LOG("%s", calSignalModeLabel(ecg_cal_unipolar));
  LOG(", 0.5 mV, ");
  LOG("%.4f", CAL_fcal);
  LOG(" Hz, 50%% duty, DHPF ");
  printHzOrBypass(ECG_hpf, 2U);
  LOG(", DLPF ");
  printHzOrBypass(ECG_lpf, 0U);
  LOGln("");
}

void printAppliedEcgSummary() {
  LOG("  Applied ECG: ");
  LOG("%.1f", ECG_samplingRate);
  LOG(" sps, ");
  LOG("%d", ECG_gain);
  LOG(" V/V, HPF ");
  printHzOrBypass(ECG_hpf, 2U);
  LOG(", LPF ");
  printHzOrBypass(ECG_lpf, 0U);
  LOG(", Notch ");
  LOG("%s", ecgNotchLabel());
  LOG(" (Q=");
  LOG("%.1f", ecg_notch_q);
  LOG(")");
  LOGln("");
}

void printBiozScanCalibrationSettings() {
  LOG("  External Scan Correction: ");
  LOG("%s", bioz_scan_cal_enabled ? "ON" : "OFF");
  LOG(" | Model: global median magnitude scale | K=");
  LOG("%.5f", bioz_scan_cal_global_k);
  LOGln(" | Phase correction: OFF");
}

void applyHumanSafeScanPreset() {
  scan_human_safe = true;
  scan_internal = false;
  scan_phase_range = BIOZ_SCAN_PHASE_REDUCED;
  scan_ahpf_mode = BIOZ_SCAN_AHPF_FIXED;
  scan_fixed_ahpf = 1U;
  scan_fast = true;
  scan_fullrange = false;
  scan_avg = 8U;
  scan_settle_samples = 48U;
  scan_current_change_settle_samples = 64U;
  scan_max_current_nA = 8000;
  scan_autorange_enable = false;
  bioz_current = 8000;
  bioz_fourleads = true;
}

void printProfileSettings(const Settings& profile) {
  LOGln("m%d", static_cast<int>(profile.current_mode));
  LOGln("A%d", static_cast<int>(profile.autostart));
  LOGln("Es%d", static_cast<int>(profile.ecg_speed));
  LOGln("Eg%d", static_cast<int>(profile.ecg_gain));
  LOGln("Ee%d", profile.ecg_threeleads ? 3 : 2);
  LOGln("Er%d", static_cast<int>(profile.ecg_rtor));
  LOGln("El%d", static_cast<int>(profile.ecg_lpf));
  LOGln("Eh%d", static_cast<int>(profile.ecg_hpf));
  LOGln("En%d", static_cast<int>(profile.ecg_notch));
  LOGln("Eq%.0f", profile.ecg_notch_q);
  LOGln("Bs%d", static_cast<int>(profile.bioz_speed));
  LOGln("Bg%d", static_cast<int>(profile.bioz_gain));
  LOGln("Ba%d", static_cast<int>(profile.bioz_ahpf));
  LOGln("Bd%d", static_cast<int>(profile.bioz_dlpf));
  LOGln("Bh%d", static_cast<int>(profile.bioz_dhpf));
  LOGln("Bf%ld", static_cast<long>(profile.bioz_frequency));
  LOGln("Bc%ld", static_cast<long>(profile.bioz_current));
  LOGln("Bp%.0f", profile.bioz_phase);
  LOGln("Bl%d", static_cast<int>(profile.bioz_leadbias));
  LOGln("Bo%d", static_cast<int>(profile.bioz_leadsoffdetect));
  LOGln("Bw%d", profile.bioz_fourleads ? 4 : 2);
  LOGln("Sa%d", static_cast<int>(profile.scan_avg));
  LOGln("Sf%d", static_cast<int>(profile.scan_fast));
  LOGln("Sr%d", static_cast<int>(profile.scan_fullrange));
  LOGln("Si%d", static_cast<int>(profile.scan_internal));
  LOGln("Sp%d", static_cast<int>(profile.scan_phase_range));
  LOGln("Sh%d", static_cast<int>(profile.scan_ahpf_mode));
  LOGln("Sv%d", static_cast<int>(profile.scan_fixed_ahpf));
  LOGln("Sx%d", static_cast<int>(profile.scan_internal_bist_ahpf));
  LOGln("St%d", static_cast<int>(profile.scan_settle_samples));
  LOGln("Sc%d", static_cast<int>(profile.scan_current_change_settle_samples));
  LOGln("Sm%ld", static_cast<long>(profile.scan_max_current_nA));
  LOGln("So%d", static_cast<int>(profile.scan_autorange_enable));
  LOGln("Sy%d", static_cast<int>(profile.scan_human_safe));
  LOGln("Cr%ld", static_cast<long>(profile.cal_resistance));
  LOGln("Cm%d", static_cast<int>(profile.cal_modulation));
  LOGln("Cf%d", static_cast<int>(profile.cal_mod_freq));
  LOGln("Ce%d", static_cast<int>(profile.ecg_cal_unipolar));
  LOGln("Cb%d", static_cast<int>(profile.bioz_cal_unipolar));
  LOGln("Ke%d", static_cast<int>(profile.bioz_scan_cal_enabled));
  LOGln("Lbm%d", static_cast<int>(profile.ble_mode));
  LOGln("Lsa%d", static_cast<int>(profile.usbDecimation));
  LOGln("Lba%d", static_cast<int>(profile.bleDecimation));
  LOGln("Lsu%ld", static_cast<long>(profile.usbThroughput));
  LOGln("Lbu%ld", static_cast<long>(profile.bleThroughput));
  LOGln("Ls%ld", static_cast<long>(profile.hostBaud));
  LOGln("Oc%d", static_cast<int>(profile.oledContrast));
  LOGln("Kg%ld", static_cast<long>(lroundf(profile.bioz_scan_cal_global_k * 1000000.0f)));
  LOGln("%s", profile.ble_en ? "LB" : "Lb");
  LOGln("Lbn%s", profile.ble_name);
  if (profile.ble_pwr == BLE_PWR_AUTO) LOGln("Lbpd");
  else LOGln("Lbp%d", profile.ble_pwr);
  LOGln("%s", profile.i2cClock == 400000 ? "LI" : "Li");
}

bool validBleName(const char* name, size_t length) {
  if (!length) return false;
  for (size_t i = 0; i < length; ++i) {
    if (name[i] < ' ' || name[i] > '~') return false;
  }
  return true;
}

bool validSettings(const Settings& p) {
  const size_t nameLength = strnlen(p.ble_name, sizeof(p.ble_name));
  return p.current_mode >= MODE_IDLE && p.current_mode <= MODE_BIOZ_SCAN &&
         p.ecg_speed <= 2 && p.ecg_gain <= 3 && (p.ecg_lpf <= 3 || p.ecg_lpf == ECG_FILTER_AUTO) &&
         (p.ecg_hpf <= 1 || p.ecg_hpf == ECG_FILTER_AUTO) &&
         (p.ecg_notch == 0 || p.ecg_notch == 50 || p.ecg_notch == 60) &&
         p.ecg_notch_q >= 1 && p.ecg_notch_q <= 100 &&
         p.bioz_speed <= 1 && p.bioz_gain <= 3 && p.bioz_ahpf <= 7 && p.bioz_dlpf <= 3 &&
         p.bioz_dhpf <= 3 && p.bioz_frequency >= 125 && p.bioz_frequency <= 128000 &&
         p.bioz_current <= 96000 && p.bioz_phase >= -360 && p.bioz_phase <= 360 &&
         p.scan_avg >= 1 && p.scan_avg <= 8 &&
         (p.scan_phase_range == BIOZ_SCAN_PHASE_FULL || p.scan_phase_range == BIOZ_SCAN_PHASE_REDUCED) &&
         p.scan_ahpf_mode >= BIOZ_SCAN_AHPF_DYNAMIC && p.scan_ahpf_mode <= BIOZ_SCAN_AHPF_BYPASS &&
         p.scan_fixed_ahpf <= 7 && (p.scan_internal_bist_ahpf <= 7 || p.scan_internal_bist_ahpf == 255) &&
         p.scan_settle_samples >= 1 && p.scan_current_change_settle_samples >= p.scan_settle_samples &&
         p.scan_current_change_settle_samples <= 64 &&
         p.scan_max_current_nA >= 55 && p.scan_max_current_nA <= 96000 &&
         (!p.scan_human_safe || (!p.scan_autorange_enable && p.scan_max_current_nA == 8000 && p.bioz_current <= 8000)) &&
         p.cal_resistance >= 1 && p.cal_resistance <= 100000 && p.cal_modulation <= 3 && p.cal_mod_freq <= 4 &&
         p.bioz_scan_cal_global_k >= 0.5f && p.bioz_scan_cal_global_k <= 2.0f &&
         p.ble_mode <= 3 && (p.ble_pwr == BLE_PWR_AUTO || (p.ble_pwr >= BLE_PWR_MIN && p.ble_pwr <= BLE_PWR_MAX)) &&
         nameLength <= BLE_NAME_MAX && validBleName(p.ble_name, nameLength) &&
         p.usbDecimation && p.bleDecimation &&
         p.usbThroughput >= 500 && p.usbThroughput <= 4000000 &&
         p.bleThroughput >= 500 && p.bleThroughput <= 4000000 &&
         p.hostBaud >= 9600 && p.hostBaud <= 2000000 &&
         (p.i2cClock == 100000 || p.i2cClock == 400000);
}

struct ProfileRecord {
  uint32_t version = 2;
  Settings values;
  uint32_t checksum = 0;
};

uint32_t profileChecksum(const ProfileRecord& record) {
  const auto* data = reinterpret_cast<const uint8_t*>(&record);
  uint32_t hash = 2166136261UL;
  for (size_t i = 0; i < offsetof(ProfileRecord, checksum); ++i) hash = (hash ^ data[i]) * 16777619UL;
  return hash;
}

const char* profileSlot(uint8_t slot) { return slot == 0 ? "profile0" : "profile1"; }

bool readProfileSlot(Preferences& prefs, uint8_t slot, ProfileRecord& record) {
  const char* key = profileSlot(slot);
  return prefs.getBytesLength(key) == sizeof(record) &&
         prefs.getBytes(key, &record, sizeof(record)) == sizeof(record) &&
         record.version == 2 && record.checksum == profileChecksum(record) && validSettings(record.values);
}

// Legacy decoding supplies defaults for the fields that the original
// multi-key profile did not store.
Settings migrateLegacyProfile(Preferences& prefs) {
  const Settings live = settings;
  settings = Settings{};
  const uint32_t k_ppm = prefs.getUInt("cal_k_ppm", BIOZ_SCAN_CAL_DEFAULT_GLOBAL_K_PPM);
  if (k_ppm >= 500000UL && k_ppm <= 2000000UL) {
    bioz_scan_cal_global_k = static_cast<float>(k_ppm) / 1000000.0f;
  }
  bioz_scan_cal_enabled = prefs.getBool("cal_en", false);

  scan_avg = prefs.getUChar("scan_avg", scan_avg);
  if (scan_avg < 1U) { scan_avg = 1U; }
  if (scan_avg > 8U) { scan_avg = 8U; }

  scan_fast = prefs.getBool("scan_fast", scan_fast);
  scan_fullrange = prefs.getBool("scan_full", scan_fullrange);
  scan_internal = prefs.getBool("scan_int", scan_internal);
  scan_phase_range = (prefs.getUChar("scan_phase", (scan_phase_range == BIOZ_SCAN_PHASE_REDUCED) ? 1U : 0U) == 1U)
                       ? BIOZ_SCAN_PHASE_REDUCED
                       : BIOZ_SCAN_PHASE_FULL;

  const uint8_t ahpf_mode = prefs.getUChar("scan_ahpf_mode", static_cast<uint8_t>(scan_ahpf_mode));
  scan_ahpf_mode = (ahpf_mode <= static_cast<uint8_t>(BIOZ_SCAN_AHPF_BYPASS))
                     ? static_cast<BIOZScanAHPFMode>(ahpf_mode)
                     : BIOZ_SCAN_AHPF_DYNAMIC;
  scan_fixed_ahpf = prefs.getUChar("scan_fixed_ahpf", scan_fixed_ahpf);
  if (scan_fixed_ahpf > 7U) {
    scan_fixed_ahpf = 1U;
  }

  scan_internal_bist_ahpf = prefs.getUChar("scan_ahpf", scan_internal_bist_ahpf);
  if ((scan_internal_bist_ahpf > 7U) && (scan_internal_bist_ahpf != 255U)) {
    scan_internal_bist_ahpf = 255U;
  }

  scan_settle_samples = prefs.getUChar("scan_settle", scan_settle_samples);
  if (scan_settle_samples < 1U) { scan_settle_samples = 1U; }
  if (scan_settle_samples > 64U) { scan_settle_samples = 64U; }

  scan_current_change_settle_samples = prefs.getUChar("scan_csettle", scan_current_change_settle_samples);
  if (scan_current_change_settle_samples < scan_settle_samples) {
    scan_current_change_settle_samples = scan_settle_samples;
  }
  if (scan_current_change_settle_samples > 64U) {
    scan_current_change_settle_samples = 64U;
  }

  scan_max_current_nA = static_cast<int32_t>(prefs.getUInt("scan_max_cur", static_cast<uint32_t>(scan_max_current_nA)));
  if (scan_max_current_nA < 55) { scan_max_current_nA = 55; }
  if (scan_max_current_nA > 96000) { scan_max_current_nA = 96000; }
  scan_autorange_enable = prefs.getBool("scan_auto", scan_autorange_enable);
  scan_human_safe = prefs.getBool("scan_hsafe", scan_human_safe);

  bioz_current = prefs.getUInt("bioz_current", bioz_current);
  if (bioz_current > 96000UL) {
    bioz_current = 96000UL;
  }
  bioz_fourleads = prefs.getBool("bioz_4wire", bioz_fourleads);
  if (scan_human_safe) {
    applyHumanSafeScanPreset();
  } else if (bioz_current > static_cast<uint32_t>(scan_max_current_nA)) {
    bioz_current = static_cast<uint32_t>(scan_max_current_nA);
  }


  const String savedName = prefs.getString("ble_name", "");
  if (validBleName(savedName.c_str(), savedName.length())) strlcpy(ble_name, savedName.c_str(), sizeof(ble_name));
  ble_en = prefs.getBool("ble_en", ble_en);
  const uint8_t mode = prefs.getUChar("ble_mode", ble_mode);
  if (mode <= 3) ble_mode = mode;
  const int8_t power = prefs.getChar("ble_pwr", ble_pwr);
  if (power >= BLE_PWR_MIN && power <= BLE_PWR_MAX) ble_pwr = power;
  const Settings migrated = settings;
  settings = live;
  return migrated;
}

ProfileState readProfile(Settings& profile) {
  Preferences prefs;
  if (!prefs.begin(BIOZ_PREF_NAMESPACE, true)) return ProfileState::Missing;
  if (prefs.isKey("active")) {
    const uint8_t slot = prefs.getUChar("active", 255);
    if (slot == 254) return ProfileState::Missing;
    ProfileRecord record;
    if (slot > 1 || !readProfileSlot(prefs, slot, record)) return ProfileState::Invalid;
    profile = record.values;
    return ProfileState::Current;
  }
  if (!prefs.isKey("schema")) return ProfileState::Missing;
  if (prefs.getUShort("schema") != BIOZ_PREF_SCHEMA_VERSION) return ProfileState::Invalid;
  profile = migrateLegacyProfile(prefs);
  return validSettings(profile) ? ProfileState::Legacy : ProfileState::Invalid;
}

bool savePreferencesProfile() {
  Preferences prefs;
  ProfileRecord record;
  record.values = settings;
  record.checksum = profileChecksum(record);
  if (!validSettings(settings) || !prefs.begin(BIOZ_PREF_NAMESPACE, false)) return false;
  const uint8_t candidate = prefs.getUChar("active", 254) == 0 ? 1 : 0;
  ProfileRecord verified;
  return prefs.putBytes(profileSlot(candidate), &record, sizeof(record)) == sizeof(record) &&
         readProfileSlot(prefs, candidate, verified) &&
         memcmp(&record, &verified, sizeof(record)) == 0 &&
         prefs.putUChar("active", candidate) == sizeof(candidate);
}

bool clearPreferencesProfile() {
  Preferences prefs;
  if (!prefs.begin(BIOZ_PREF_NAMESPACE, false) || prefs.putUChar("active", 254) != 1) return false;
  // The selector prevents a partially erased legacy profile from reappearing.
  if (prefs.isKey("schema")) prefs.remove("schema");
  if (prefs.isKey("profile0")) prefs.remove("profile0");
  if (prefs.isKey("profile1")) prefs.remove("profile1");
  return true;
}

// Apply current settings to AFE (setup based on mode)
void applySettings() {
  const ModeRuntimePolicy policy = getModeRuntimePolicy(current_mode);

  if (measurement_running) {
    LOGln("Stopping measurement before applying new settings...");
    stopMeasurement();
  }

  LOGI("Applying settings for mode: %s", getModeName(current_mode));

  switch (current_mode) {
    case MODE_ECG:
      afe.setupECG(ecg_speed, ecg_gain, ecg_threeleads);
      afe.setECGfilter(resolvedEcgLpfSelector(current_mode), resolvedEcgHpfSelector(current_mode));
      configureEcgNotchFilter();
      applyModeFifoThresholds(policy);
      if (!ecg_rtor) {
        afe.setDefaultNoRtoR();
        RTOR_data.clear();
      }
      LOGln("ECG mode configured");
      printAppliedEcgSummary();
      break;

    case MODE_BIOZ:
      afe.setupBIOZ(bioz_speed, bioz_gain, bioz_ahpf, bioz_dlpf, bioz_dhpf,
                    bioz_frequency, bioz_current, bioz_phase,
                    bioz_leadbias, bioz_leadsoffdetect, bioz_fourleads);
      applyModeFifoThresholds(policy);
      LOGln("BIOZ mode configured");
      printAppliedBiozSummary();
      break;

    case MODE_ECG_BIOZ:
      afe.setupECGandBIOZ(ecg_speed, ecg_gain, ecg_threeleads,
                          bioz_speed, bioz_gain, bioz_dlpf, bioz_dhpf,
                          bioz_frequency, bioz_current, bioz_phase,
                          bioz_leadbias, bioz_leadsoffdetect, bioz_fourleads);
      afe.setECGfilter(resolvedEcgLpfSelector(current_mode), resolvedEcgHpfSelector(current_mode));
      configureEcgNotchFilter();
      applyModeFifoThresholds(policy);
      if (!ecg_rtor) {
        afe.setDefaultNoRtoR();
        RTOR_data.clear();
      }
      LOGln("ECG+BIOZ mode configured");
      printAppliedEcgSummary();
      printAppliedBiozSummary();
      break;

    case MODE_ECG_CAL:
      afe.setupECGSignalCalibration(ecg_speed, ecg_gain);
      afe.setECGfilter(resolvedEcgLpfSelector(current_mode), resolvedEcgHpfSelector(current_mode));
      configureEcgNotchFilter();
      afe.setTestSignal(true, false, ecg_cal_unipolar, true, 0b100, 50);
      applyModeFifoThresholds(policy);
      LOGln("ECG calibration mode configured");
      printAppliedEcgSignalCalibrationSummary();
      break;

    case MODE_BIOZ_CAL:
      afe.setupBIOZSignalCalibration(bioz_speed, bioz_gain);
      applyModeFifoThresholds(policy);
      afe.setTestSignal(BIOZ_CAL_ROUTE_ECG, BIOZ_CAL_ROUTE_BIOZ, bioz_cal_unipolar,
                        BIOZ_CAL_0P5_MV, BIOZ_CAL_FCAL_1HZ, BIOZ_CAL_DUTY_PERCENT);
      afe.setBIOZfilter(BIOZ_CAL_AHPF_BYPASS, BIOZ_CAL_DLPF_BYPASS, BIOZ_CAL_DHPF_BYPASS);
      LOG("BIOZ calibration mode configured: raw ");
      LOG("%s", calSignalModeLabel(bioz_cal_unipolar));
      LOGln(" 0.5mV VCAL at ~1Hz, filters bypassed");
      printAppliedBiozSignalCalibrationSummary();
      break;

    case MODE_BIOZ_INTERNAL_CAL:
      afe.setupBIOZImpedanceCalibration(bioz_speed, bioz_gain, bioz_ahpf, bioz_dlpf, bioz_dhpf,
                                         bioz_frequency, bioz_current, bioz_phase,
                                         cal_resistance, cal_modulation, cal_mod_freq);
      applyModeFifoThresholds(policy);
      LOGln("BIOZ internal calibration mode configured");
      printAppliedBiozSummary();
      LOG("  Applied BIST: RNOM ");
      LOG("%.1f", BIOZ_test_rnom);
      LOG(" Ohm, RMOD ");
      LOG("%.1f", BIOZ_test_rmod);
      LOG(" Ohm, RMOD freq ");
      LOG("%.4f", BIOZ_test_frequency);
      LOGln(" Hz");
      break;

    case MODE_BIOZ_EXTERNAL_CAL:
      afe.setupBIOZExternalImpedanceCalibration(bioz_frequency, bioz_phase);
      applyModeFifoThresholds(policy);
      LOGln("BIOZ external calibration mode configured");
      printAppliedBiozSummary();
      break;

    case MODE_BIOZ_SCAN:
      {
        BIOZScanConfig config;
        config.avg = scan_avg;
        config.fast = scan_fast;
        config.fourleads = bioz_fourleads;
        config.freq_end_index = scan_fullrange ? (MAX30001_BIOZ_NUM_FREQUENCIES - 1U) : 7U;
        config.phase_range = scan_phase_range;
        config.ahpf_mode = scan_ahpf_mode;
        config.fixed_ahpf = scan_fixed_ahpf;
        config.use_internal_resistor = scan_internal;
        config.internal_resistor_ohm = static_cast<uint16_t>(cal_resistance);
        config.internal_bist_ahpf = scan_internal_bist_ahpf;
        config.initial_current_nA = bioz_current;
        config.max_current_nA = scan_max_current_nA;
        config.autorange_enable = scan_autorange_enable;
        config.settle_samples = scan_settle_samples;
        config.current_change_settle_samples = scan_current_change_settle_samples;
        afe.setupBIOZScan(config);
        LOGI("BIOZ scan mode configured (%s)", scan_internal ? "internal resistor" : "external electrodes");
        LOGI("Requested scan start current: %ld nA | max current: %ld nA | autorange: %s | phase range: %s | AHPF mode: %s | fixed AHPF: %s | internal AHPF: %s | settle: %u samples | current-change settle: %u samples",
             static_cast<long>(config.initial_current_nA),
             static_cast<long>(config.max_current_nA),
             config.autorange_enable ? "ON" : "OFF",
             scanPhaseRangeLabel(config.phase_range),
             scanAhpfModeLabel(config.ahpf_mode),
             scanAhpfOverrideLabel(config.fixed_ahpf),
             scanAhpfOverrideLabel(config.internal_bist_ahpf),
             config.settle_samples,
             config.current_change_settle_samples);
      }
      break;

    case MODE_IDLE:
      afe.enableAFE(false, false, false);
      LOGln("IDLE mode - AFE disabled");
      break;

    default:
      LOGE("Unknown mode");
      break;
  }
}

void applyLinkSettings() {
  usbOutput.decimation = settings.usbDecimation;
  bleOutput.decimation = settings.bleDecimation;
  usbOutput.throughput = settings.usbThroughput;
  bleOutput.throughput = settings.bleThroughput;
  usbOutput.phase = bleOutput.phase = 0;
}

bool verifyAfeStart() {
  const ModeRuntimePolicy policy = getModeRuntimePolicy(current_mode);
  afe.readAllRegisters();
  const uint32_t value = cnfg_gen.all & 0xffffff;
  return value != 0xffffff &&
         (!policy.expect_ecg || cnfg_gen.bit.en_ecg == 1) &&
         (!policy.expect_bioz || cnfg_gen.bit.en_bioz == 1);
}

bool applyConfiguration(const Settings& requested, bool resume) {
  const Settings candidate = requested; // requested may alias the live settings
  if (!validSettings(candidate)) {
    LOGE("Invalid profile settings");
    return false;
  }
  if (candidate.current_mode == MODE_BIOZ_SCAN && candidate.scan_internal && candidate.cal_resistance > UINT16_MAX) {
    LOGE("Internal scan resistor must be 1..65535 Ohm");
    return false;
  }
  const Settings previous = settings;
  const Settings previousApplied = appliedSettings;
  const bool wasRunning = measurement_running;
  if (candidate.current_mode != MODE_IDLE && !afeSpiHealthy()) {
    ++configurationFailures;
    lastAfeFailure = "SPI check before configure";
    if (wasRunning) stopMeasurement();
    afeAvailable = false;
    lastAfeRecovery = "AFE unavailable before apply";
    LOGE("MAX30001G SPI check failed before configuration");
    return false;
  }
  if (wasRunning) stopMeasurement();
  settings = candidate;
  applySettings();
  if (resume && current_mode != MODE_IDLE) startMeasurement();
  if (current_mode != MODE_IDLE && (!afeSpiHealthy() || (measurement_running && !verifyAfeStart()))) {
    ++configurationFailures;
    lastAfeFailure = "configuration readback";
    if (measurement_running) stopMeasurement();
    settings = previousApplied;
    applySettings();
    if (wasRunning && settings.current_mode != MODE_IDLE) startMeasurement();
    const bool rollbackOK = afeSpiHealthy() && (!measurement_running || verifyAfeStart());
    if (!rollbackOK && measurement_running) stopMeasurement();
    if (!rollbackOK) afe.stop();
    afeAvailable = rollbackOK;
    lastAfeRecovery = rollbackOK ? "previous AFE configuration restored" : "AFE rollback failed";
    settings = previous;
    LOGE("MAX30001G configuration failed; %s", lastAfeRecovery);
    return false;
  }
  appliedSettings = settings;
  if (current_mode != MODE_IDLE) afeAvailable = true;
  return true;
}

void scheduleRadio(LifecycleAction action, const Settings& previous, const Settings& previousApplied,
                   bool previousRunning, bool restoreProfile) {
  radioRollback = {previous, previousApplied, previousRunning, ble_on, restoreProfile, true,
                   activeBleMode, activeBlePower, {}};
  strlcpy(radioRollback.activeName, activeBleName, sizeof(radioRollback.activeName));
  lifecycleAction = action;
}

void requestLiveProfile(const Settings& candidate) {
  const Settings previous = settings;
  const Settings previousApplied = appliedSettings;
  const bool running = measurement_running;
  if (!applyConfiguration(candidate, running)) return;
  applyLinkSettings();
  applyPanelSettings();
  LifecycleAction action = LifecycleAction::None;
  if (ble_on && !ble_en) action = LifecycleAction::StopBle;
  else if (!ble_on && ble_en) action = LifecycleAction::StartBle;
  else if (ble_on && (activeBleMode != ble_mode || activeBlePower != ble_pwr ||
                     strcmp(activeBleName, ble_name) != 0)) action = LifecycleAction::RestartBle;
  if (action != LifecycleAction::None) {
    scheduleRadio(action, previous, previousApplied, running, true);
    LOGI("Settings applied; BLE transition pending");
  } else LOGI("Profile applied");
}

void printHeaders() {
  const ModeRuntimePolicy policy = getModeRuntimePolicy(current_mode);
  if (policy.expect_scan) {
    const Settings& output = measurement_running ? appliedSettings : settings;
    LOGln("frequency_hz,magnitude_ohm,phase_deg%s",
          output.bioz_scan_cal_enabled && !output.scan_internal ? ",reliability" : "");
    return;
  }
  if (policy.expect_ecg) LOGln("%s grouped samples%s", policy.ecg_label,
                              policy.expect_bioz ? " (optional when the BIOZ group arrives first)" : "");
  if (policy.expect_bioz) LOGln("%s grouped samples", policy.bioz_label);
  if (policy.expect_ecg && current_mode != MODE_ECG_CAL && (measurement_running ? appliedSettings.ecg_rtor : ecg_rtor))
    LOGln("RR [ms], HR [bpm] (optional groups after sample groups)");
  if (!policy.expect_ecg && !policy.expect_bioz) LOGln("Off mode defines no telemetry records.");
}

void printLinkStatus(bool bluetooth) {
  const LinkOutput& link = bluetooth ? bleOutput : usbOutput;
  LOGln("%s queued %u bytes, transport accepted %lu bytes; drops: record %lu, reply %lu, diagnostic %lu, spectrum %lu; session resets %lu",
        bluetooth ? "BLE" : "USB", static_cast<unsigned>(link.queue.available()),
        (unsigned long)link.accepted, (unsigned long)link.recordsDropped, (unsigned long)link.repliesDropped,
        (unsigned long)link.diagnosticsDropped, (unsigned long)link.spectraLost, (unsigned long)link.resets);
  if (bluetooth) {
    LOGln("Radio %s, peer %s, notifications %s, submitted %lu bytes this start, stall recoveries %lu",
          bleShutdownIncomplete ? "shutdown incomplete" : ble_on ? "on" : "off",
          ble_on && ble.isConnected() ? "connected" : "absent", bleReady() ? "ready" : "unavailable",
          (unsigned long)(ble_on ? ble.getBytesTx() : 0), (unsigned long)bleStallRecoveries);
    LOGln("Active name %s; last BLE failure %s", ble_on ? activeBleName : "--", lastBleFailure);
  } else {
    LOGln("Bus %s, host %s", usbBusPresent ? "present" : "absent", Serial ? "ready" : "unavailable");
  }
}

void printLinkRate(bool bluetooth) {
  const auto policy = getModeRuntimePolicy(current_mode);
  const auto& link = bluetooth ? bleOutput : usbOutput;
  if (policy.expect_scan) {
    LOGln("BIOZ scan exports all completed bins together, independent of decimation.");
    return;
  }
  const float biozRate = measurement_running ? BIOZ_samplingRate : requestedBiozSamplingRateSps(bioz_speed);
  const float ecgRate = measurement_running ? ECG_samplingRate : requestedEcgSamplingRateSps(ecg_speed);
  const float rate = policy.expect_bioz ? biozRate / max(1, (int)active_bioz_fifo_threshold) :
                     policy.expect_ecg ? ecgRate / max(1, (int)active_ecg_fifo_threshold) : 0;
  LOGln("%s nominal grouped records %.2f/s after factor %u; FIFO batches can coalesce",
        bluetooth ? "BLE" : "USB", rate / link.decimation, link.decimation);
}

void printRegisters(char command) {
  if (command == 't') {
    afe.readStatusRegisters();
    LOGln("STATUS = 0x%06lx", (unsigned long)(status.all & 0xffffff));
    return;
  }
  afe.readAllRegisters();
  if (command == 'r') {
    LOGln("STATUS = 0x%06lx, INFO = 0x%06lx", (unsigned long)status.all, (unsigned long)info.all);
    LOGln("EN_INT1 = 0x%06lx, EN_INT2 = 0x%06lx", (unsigned long)en_int1.all, (unsigned long)en_int2.all);
    LOGln("MNGR_INT = 0x%06lx, MNGR_DYN = 0x%06lx", (unsigned long)mngr_int.all, (unsigned long)mngr_dyn.all);
  }
  LOGln("CNFG_GEN = 0x%06lx, CNFG_CAL = 0x%06lx", (unsigned long)cnfg_gen.all, (unsigned long)cnfg_cal.all);
  LOGln("CNFG_EMUX = 0x%06lx, CNFG_ECG = 0x%06lx", (unsigned long)cnfg_emux.all, (unsigned long)cnfg_ecg.all);
  LOGln("CNFG_BMUX = 0x%06lx, CNFG_BIOZ = 0x%06lx", (unsigned long)cnfg_bmux.all, (unsigned long)cnfg_bioz.all);
  LOGln("CNFG_BIOZ_LC = 0x%06lx, CNFG_RTOR1 = 0x%06lx, CNFG_RTOR2 = 0x%06lx",
        (unsigned long)cnfg_bioz_lc.all, (unsigned long)cnfg_rtor1.all, (unsigned long)cnfg_rtor2.all);
}

// USER INTERFACE
//////////////////////////////////////////////////////////////////////////////////////////////

// Help Menu
void helpMenu() {
  constexpr char border[]  = "=====================================================================================";
  constexpr char divide[]  = "|-----------------------------------------|-----------------------------------------|";
  constexpr char ddivide[] = "|=========================================|=========================================|";
  auto row = [](const char* left, const char* right) {
    LOGln("| %-39s | %-39s |", left, right);
  };
  LOGln("%s", border);
  char title[80];
  snprintf(title, sizeof(title), "MediBrick ECG and BIOZ Firmware %s", FIRMWARE_VERSION);
  LOGln("| %-81s |", title);
  LOGln("%s", border);

  row("GENERAL COMMANDS",                        "DATA AND START/STOP");
  LOGln("%s", divide);
  row("?: help; s: settings; i: boot/status",    "H: telemetry fields");
  row("x: reboot",                               "z: toggle data reporting");
  row("D9 button: tap to cycle pages",           "zS/zs: USB; zB/zb: BLE; zA/za: both");
  row(" hold 2 s and release to sleep",         " uppercase enables, lowercase disables");
  row("l / l0..5: logger level",                 ">: start; <: stop; .: toggle");
  row(" 0 debug, 1 info (default), 2 warning",   "A / A0 / A1: show/off/on autostart");
  row(" 3 error, 4 critical, 5 none",             " default A0; telemetry off at boot");
  LOGln("%s", ddivide);

  row("PERSISTENCE",                             "MEASUREMENT MODES");
  LOGln("%s", divide);
  row("Ps: save settings",                       "m: mode and run state; m0: Off");
  row("Pl: load/apply settings",                 "m1: ECG; m2: BIOZ; m3: ECG + BIOZ");
  row("Pc: clear saved settings",                "m4/m5: ECG/BIOZ signal calibration");
  row("Pr: apply defaults in RAM",               "m6/m7: int/ext impedance calibration");
  row("Pd: show saved settings",                 "m8: BIOZ spectroscopy");
  LOGln("%s", ddivide);

  row("AFE STATUS AND DATA",                     "AFE CONTROL");
  LOGln("%s", divide);
  row("h: health; r/t/p: all/status/cfg regs",   "a: apply; w: reset AFE; y: sync");
  row("E/B: latest ECG/BIOZ sample",             "k: clear latched status flags");
  row("c: reset session sample count",           "(: save register snapshot in RAM");
  row("f: FIFO reset",                           "): restore register snapshot");
  row("",                                        " a stops acquisition; > starts it");
  LOGln("%s", ddivide);

  row("ENGINEERING: ECG",                        "ENGINEERING: BIOZ");
  LOGln("%s", divide);
  row("Es: status; Es0..2: rate   (Es1)",        "Bs: status; Bs0..1: rate (Bs0)");
  row("Eg0..3: gain               (Eg2)",        "Bg0..3: gain             (Bg1)");
  row("Ee2/3: leads               (Ee3)",        "Ba0..7: analog HPF       (Ba1)");
  row("Er0/1: R-to-R              (Er1)",        "Bd0..3: digital LPF      (Bd1)");
  row("El0..3/255: LPF          (El255)",        "Bh0..3: digital HPF      (Bh0)");
  row("Eh0..1/255: HPF          (Eh255)",        "Bf125..128000 Hz      (Bf8000)");
  row("  255 selects the mode default",          "Bc0..96000 nA         (Bc8000)");
  row("En0/50/60: notch off/Hz    (En0)",        "Bp-360..360 degrees      (Bp0)");
  row("Eq1..100: notch Q         (Eq20)",        "Bw2/4: wires             (Bw2)");
  row("",                                        "Bl0/1: lead bias off/on  (Bl1)");
  row("",                                        "Bo0/1: lead-off detect   (Bo0)");
  LOGln("%s", ddivide);

  row("ENGINEERING: BIOZ SCAN",                  "ENGINEERING: CALIBRATION");
  LOGln("%s", divide);
  row("Sa1..8: averages           (Sa8)",        "Cr1..100000: resistor Ohm  (Cr1000)");
  row("Sf0/1: fast                (Sf0)",        "Cm0..3: modulation            (Cm0)");
  row("Sr0/1: reduced/full freq   (Sr0)",        "Cf0..4: modulation rate       (Cf3)");
  row("Si0/1: external/internal   (Si0)",        "Ce0/1: ECG bipolar/unipolar   (Ce1)");
  row("Sp0/1: full/reduced phase  (Sp0)",        "Cb0/1: BIOZ bipolar/unipolar  (Cb0)");
  row("Sh0..2: AHPF dyn/fix/bypass (Sh0)",       "Kp: show scan correction");
  row("Sv0..7: fixed AHPF         (Sv1)",        "Kr: reset scan correction");
  row("Sx0..7/255: int AHPF     (Sx255)",        "Kg500000..2000000 ppm   (Kg1250650)");
  row("St1..64: settle samples    (St24)",       "Ke0/1: scan correction off/on (Ke0)");
  row("Sc1..64: current settle    (Sc24)",       " internal scan uses Cr1..65535");
  row("Sm55..96000 nA: max     (Sm96000)",       "");
  row("So0/1: autorange            (So1)",       "");
  row("Sy0/1: fixed-current off/on (Sy0)",       "");
  LOGln("%s", ddivide);

  row("LINK: USB",                               "LINK: BLUETOOTH");
  LOGln("%s", divide);
  row("Lsa / Lsa1..255: decimation",             "Lba / Lba1..255: decimation");
  row("Lsu / Lsu500..4000000 bytes/s estimate",  "Lbu / Lbu500..4000000 bytes/s estimate");
  row("Lss: status; Lsr: nominal grouped rates", "Lbs: status; Lbr: nominal grouped rates");
  row("Ls9600..2000000: UART baud, at boot",     "Lbn<name>: printable ASCII");
  row(" native USB CDC ignores baud",           " 21-char cap, at next radio start");
  row("",                                        "Lb / LB: stop / start BLE (default LB)");
  row("",                                        "Lbm0..3: BLE mode (Lbm0)");
  row("",                                        " 0 Fast, 1 LowPower, 2 LongRange");
  row("",                                        " 3 Balanced; mode change restarts BLE");
  row("",                                        "Lbp-24..9 dBm / Lbpd: default power");
  LOGln("%s", ddivide);

  row("ENGINEERING: OLED",                       "LINK: I2C");
  LOGln("%s", divide);
  row("O / o: OLED on/off, session only",        "Li / LI: 100 / 400 kHz; Lir: restart");
  row("Oc / Oc0..255: contrast",                 "");
  LOGln("%s", ddivide);
  row("Ps saves settings for the next boot", "");
  LOGln("%s", border);
}

// Show Current Settings
void showSettings() {
  LOGln("================================================================================");
  LOGln("Current Settings:");
  LOGln("================================================================================");
  LOG("Mode: ");
  LOG("%s", getModeName(current_mode));
  LOG(" | Running: ");
  LOG("%s", measurement_running ? "YES" : "NO");
  LOG(" | Data Display: ");
  LOGln("%s", data_reporting ? "ON" : "OFF");
  LOG("Data Output: USB ");
  LOG("%s", (data_reporting && (data_output_mask & DATA_OUT_SERIAL)) ? "ON" : "OFF");
  LOG(" | BLE ");
  LOGln("%s", (data_reporting && (data_output_mask & DATA_OUT_BLE)) ? "ON" : "OFF");
  printProfileSettings(settings);
  printLinkStatus(true);
  LOG("FIFO Thresholds: ECG ");
  LOG("%u", active_ecg_fifo_threshold);
  LOG(" samples | BIOZ ");
  LOG("%u", active_bioz_fifo_threshold);
  LOGln(" samples");
  LOGln("--------------------------------------------------------------------------------");
  LOGln("ECG Settings:");
  LOG("  Requested Speed: ~");
  LOG("%.0f", requestedEcgSamplingRateSps(ecg_speed));
  LOG(" sps (selector ");
  LOG("%u", ecg_speed);
  LOGln(")");
  LOG("  Requested Gain: ");
  LOG("%d", 20 << ecg_gain);
  LOG(" V/V (selector ");
  LOG("%u", ecg_gain);
  LOGln(")");
  printRequestedEcgFilterSummary(current_mode);
  LOG("  Leads: ");
  LOGln("%s", ecg_threeleads ? "3-lead" : "2-lead");
  LOG("  R-to-R: ");
  LOGln("%s", onOffLabel(ecg_rtor));
  if (current_mode == MODE_ECG_CAL) {
    LOGln("  Note: ECG signal calibration uses internal VCAL; ECG digital HPF/LPF remain active.");
    printAppliedEcgSignalCalibrationSummary();
  } else if (current_mode == MODE_ECG || current_mode == MODE_ECG_BIOZ) {
    printAppliedEcgSummary();
  }
  LOGln("--------------------------------------------------------------------------------");
  LOGln("BIOZ Settings:");
  LOG("  Requested Speed: ~");
  LOG("%.0f", requestedBiozSamplingRateSps(bioz_speed));
  LOG(" sps (selector ");
  LOG("%u", bioz_speed);
  LOGln(")");
  LOG("  Requested Gain: ");
  LOG("%d", 10 * (1 << bioz_gain));
  LOG(" V/V (selector ");
  LOG("%u", bioz_gain);
  LOGln(")");
  LOG("  Requested AHPF: ");
  printHzOrBypass(requestedBiozAhpfHz(bioz_ahpf), 0U);
  LOG(" (selector ");
  LOG("%u", bioz_ahpf);
  LOG(") | Requested DLPF: ");
  printHzOrBypass(requestedBiozDlpfHz(bioz_dlpf), 0U);
  LOG(" (selector ");
  LOG("%u", bioz_dlpf);
  LOG(") | Requested DHPF: ");
  printHzOrBypass(requestedBiozDhpfHz(bioz_dhpf), 2U);
  LOG(" (selector ");
  LOG("%u", bioz_dhpf);
  LOGln(")");
  LOG("  Requested Frequency: ");
  LOG("%lu", static_cast<unsigned long>(bioz_frequency));
  LOG(" Hz | Requested Current: ");
  LOG("%lu", static_cast<unsigned long>(bioz_current));
  LOG(" nA | Requested Phase: ");
  LOG("%.1f", bioz_phase);
  LOGln(" deg");
  LOG("  Lead Bias: ");
  LOG("%s", onOffLabel(bioz_leadbias));
  LOG(" | Lead-Off Detect: ");
  LOG("%s", onOffLabel(bioz_leadsoffdetect));
  LOG(" | Wires: ");
  LOGln("%s", bioz_fourleads ? "4-wire" : "2-wire");
  if (current_mode == MODE_BIOZ_CAL) {
    LOGln("  Note: signal calibration overrides normal BIOZ drive frequency/current/phase and forces bypass filters.");
    printAppliedBiozSignalCalibrationSummary();
  } else if (current_mode == MODE_BIOZ || current_mode == MODE_ECG_BIOZ ||
             current_mode == MODE_BIOZ_INTERNAL_CAL || current_mode == MODE_BIOZ_EXTERNAL_CAL) {
    printAppliedBiozSummary();
  }
  LOGln("--------------------------------------------------------------------------------");
  LOGln("Scan Settings:");
  LOG("  Averages: ");
  LOG("%u", scan_avg);
  LOG(" | Fast Mode: ");
  LOG("%s", scan_fast ? "ON" : "OFF");
  LOG(" | Full Range: ");
  LOG("%s", scan_fullrange ? "ON" : "OFF");
  LOG(" | Source: ");
  LOGln("%s", scan_internal ? "Internal Resistor" : "External");
  LOG("  Phase Range: ");
  LOG("%s", scanPhaseRangeLabel(scan_phase_range));
  LOG(" | AHPF Mode: ");
  LOG("%s", scanAhpfModeLabel(scan_ahpf_mode));
  LOG(" | Fixed AHPF: ");
  LOG("%s", scanAhpfOverrideLabel(scan_fixed_ahpf));
  LOG(" | Internal BIST AHPF: ");
  LOG("%s", scanAhpfOverrideLabel(scan_internal_bist_ahpf));
  LOG(" | Settle: ");
  LOG("%u", scan_settle_samples);
  LOG(" | Current Settle: ");
  LOGln("%u", scan_current_change_settle_samples);
  LOG("  Max Current: ");
  LOG("%ld", static_cast<long>(scan_max_current_nA));
  LOG(" nA | Autorange: ");
  LOG("%s", scan_autorange_enable ? "ON" : "OFF");
  LOG(" | Human-Safe Preset: ");
  LOGln("%s", scan_human_safe ? "ON" : "OFF");
  printBiozScanCalibrationSettings();
  LOGln("--------------------------------------------------------------------------------");
  LOGln("Calibration Settings:");
  LOG("  Requested Resistor: ");
  LOG("%lu", static_cast<unsigned long>(cal_resistance));
  LOG(" Ohm | Requested Modulation: ");
  if (cal_modulation == 0U) {
    LOG("DC only");
  } else {
    LOG("%.1f", requestedCalibrationModulationOhm(cal_resistance, cal_modulation));
    LOG(" Ohm step");
  }
  LOG(" (selector ");
  LOG("%u", cal_modulation);
  LOG(") | Requested Mod Frequency: ");
  LOG("%.4f", requestedCalibrationModulationFrequencyHz(cal_mod_freq));
  LOG(" Hz (selector ");
  LOG("%u", cal_mod_freq);
  LOGln(")");
  LOG("  ECG Sig Mode: ");
  LOG("%s", calSignalModeLabel(ecg_cal_unipolar));
  LOG(" | BIOZ Sig Mode: ");
  LOGln("%s", calSignalModeLabel(bioz_cal_unipolar));
  if (current_mode == MODE_BIOZ_INTERNAL_CAL) {
    LOG("  Applied BIST: RNOM ");
    LOG("%.1f", BIOZ_test_rnom);
    LOG(" Ohm, RMOD ");
    LOG("%.1f", BIOZ_test_rmod);
    LOG(" Ohm, RMOD freq ");
    LOG("%.4f", BIOZ_test_frequency);
    LOGln(" Hz");
  }
  LOGln("================================================================================");
}

/******************************************************************************************************/
// Command Handlers
/******************************************************************************************************/

void handleGeneralCommand(char cmd) {
  switch (cmd) {
    case '?':  // Help
      helpMenu();
      break;

    case 's':  // Show settings
      showSettings();
      break;

    case 'h':  // Health check
      {
        LOGln("Running health check...");
        HealthCheckResult result = afe.healthCheck();
        const bool info_ok = (result.info_reg != 0U);
        const bool status_ok = !result.fault_present;
        LOG("SPI OK: ");
        LOGln("%s", result.spi_ok ? "YES" : "NO");
        LOG("INFO OK: ");
        LOGln("%s", info_ok ? "YES" : "NO");
        LOG("STATUS OK: ");
        LOGln("%s", status_ok ? "YES" : "NO");
        LOG("INFO REG: 0x");
        LOGln("%02X", result.info_reg);
        LOG("STATUS REG: 0x");
        LOGln("%06lX", static_cast<unsigned long>(result.status_reg));
        LOG("PLL Unlocked: ");
        LOGln("%s", result.pll_unlocked ? "YES" : "NO");
        LOG("Fault Present: ");
        LOGln("%s", result.fault_present ? "YES" : "NO");
        LOG("Overall: ");
        LOGln("%s", result.spi_ok && info_ok && status_ok ? "PASS" : "FAIL");
      }
      break;

    case 'i':
      LOGln("== Boot and system ==");
      LOGln("%s", bootReport);
      LOGln("Uptime %lu s, loop %lu passes/s (latest %lu ms window)",
            millis() / 1000UL, (unsigned long)loopRate, (unsigned long)rateWindowMs);
      LOGln("8-bit heap free %u, minimum %u, largest block %u bytes",
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
#ifdef ECG_CPU_RUNTIME_STATS
      if (cpuWindowReady) {
        for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core)
          LOGln("Core %d estimated busy %.1f%% over the latest loop window", core, cpuBusy[core]);
      } else LOGln("CPU observation window warming up");
#else
      LOGln("Per-core CPU idle runtime unavailable on this build");
#endif
      LOGln("== Acquisition ==");
      LOGln("Mode m%d %s, %s, A%d; AFE %s", current_mode, getModeName(current_mode),
            measurement_running ? "RUNNING" : "STOPPED", settings.autostart, afeAvailable ? "available" : "unavailable");
      LOGln("Configuration failures %lu, acquisition timeouts %lu; last %s; recovery %s",
            (unsigned long)configurationFailures, (unsigned long)acquisitionFaults, lastAfeFailure, lastAfeRecovery);
      LOGln("ECG requested %.2f, driver %.2f; BIOZ requested %.2f, driver %.2f samples/s",
            requestedEcgSamplingRateSps(ecg_speed), ECG_samplingRate,
            requestedBiozSamplingRateSps(bioz_speed), BIOZ_samplingRate);
      LOGln("Observed foreground drains ECG %.2f and BIOZ %.2f samples/s over %lu ms",
            observedEcgRate, observedBiozRate, (unsigned long)rateWindowMs);
      LOGln("Accepted ECG %lu, BIOZ %lu, RR %lu, spectrum bins %lu; FIFO flags ECG %lu, BIOZ %lu",
            (unsigned long)ecgSamples, (unsigned long)biozSamples, (unsigned long)rtor_seen_count,
            (unsigned long)spectrumBins, (unsigned long)ecgFifoEvents, (unsigned long)biozFifoEvents);
      LOGln("Driver interrupt-service flags ECG %lu, BIOZ %lu, RR %lu",
            (unsigned long)ecgServiceFlags, (unsigned long)biozServiceFlags, (unsigned long)rtorServiceFlags);
      LOGln("Last drain age ECG %ld, BIOZ %ld ms (-1 unavailable); max AFE update %lu us",
            ecgSamples ? (long)(millis() - last_ecg_data_ms) : -1L,
            biozSamples ? (long)(millis() - last_bioz_data_ms) : -1L, (unsigned long)maxAcquisitionUs);
      LOGln("Max AFE service gap %lu us. Exact FIFO sample loss, ISR edge count and sample timestamps unavailable",
            (unsigned long)maxAcquisitionGapUs);
      LOGln("Session ECG + BIOZ samples %lu (c resets); pending RR overflow %lu; formatter drops %lu",
            (unsigned long)sample_count, (unsigned long)rtor_dropped_count, (unsigned long)formatterDrops);
      LOGln("== Links ==");
      printDataOutputSettings();
      printLinkStatus(false);
      printLinkStatus(true);
      LOGln("== I2C and power ==");
      printPanelStatus();
      printPowerStatus();
      break;

    case 'O': setDisplayEnabled(true); break;
    case 'o': setDisplayEnabled(false); break;
    case 'H': printHeaders(); break;
    case 'E':
    case 'B': {
      const auto policy = getModeRuntimePolicy(current_mode);
      const bool ecg = cmd == 'E';
      const char* label = ecg ? policy.ecg_label : policy.bioz_label;
      const bool valid = ecg ? validEcgSample && !ecg_timeout_reported : validBiozSample && !bioz_timeout_reported;
      if (!measurement_running || !label || !valid) LOGln("%s fresh reading unavailable", ecg ? "ECG" : "BIOZ");
      else LOGln("%s%.*f", label, ecg ? 3 : policy.bioz_raw ? 0 : 2, ecg ? latestEcg : latestBioz);
      break;
    }
    case 'A': LOGln("A%d", settings.autostart); break;
    case 'm': LOGln("m%d %s, %s", current_mode, getModeName(current_mode),
                    measurement_running ? "RUNNING" : "STOPPED"); break;
    case 'l': LOGln("l%d", logGetLevel()); break;
    case 'r':
    case 't':
    case 'p':
      printRegisters(cmd);
      break;

    case '(':  // Save config
      afe.saveConfig();
      LOGln("Configuration saved to snapshot");
      break;

    case ')':  // Restore config
      afe.restoreConfig();
      LOGln("Configuration restored from snapshot");
      break;

    case 'w':  // Software reset
      LOGln("Performing software reset...");
      afe.swReset();
      delay(500);
      LOGln("Reset complete. Reinitialize before use.");
      measurement_running = false;
      current_mode = MODE_IDLE;
      break;

    case 'x':
      LOGI("Rebooting");
      lifecycleAction = LifecycleAction::Reboot;
      break;

    case 'y':  // Synchronize
      LOGln("Synchronizing...");
      afe.synch();
      LOGln("Sync complete");
      break;

    case 'k':  // Clear latched status flags
      afe.clearLatchedStatusFlags();
      LOGln("Latched status flags cleared");
      break;

    case 'f':  // FIFO reset
      afe.FIFOReset();
      LOGln("FIFO reset");
      break;

    case 'c':  // Reset sample counter
      sample_count = 0;
      LOGln("Sample counter reset");
      break;

    case 'z':  // Toggle data display
      data_reporting = !data_reporting;
      if (data_reporting && data_output_mask == 0U) {
        data_output_mask = DATA_OUT_ALL;
      }
      printDataOutputSettings();
      break;

    case 'a':  // Apply settings
      applyConfiguration(settings, false);
      break;

    case '.':  // Toggle start/stop
      toggleMeasurement();
      break;

    case '>':  // Start
      requestStartMeasurement();
      break;

    case '<':  // Stop
      if (measurement_running) {
        stopMeasurement();
      } else {
        LOGln("Not running");
      }
      break;

    default:
      LOGE("Unknown command");
      break;
  }
}

void handleParameterCommand(const char* command) {
  const size_t command_len = strlen(command);
  const char cmd1 = command[0];
  const char cmd2 = (command_len > 1U) ? command[1] : '\0';
  const char* numeric_text = (cmd1 == 'l') ? &command[1] : &command[2];
  char* numeric_end = nullptr;
  errno = 0;
  const long value = strtol(numeric_text, &numeric_end, 10);
  const bool numeric_valid = numeric_text[0] != ' ' && numeric_text[0] != '\t' &&
                             numeric_end != numeric_text && *numeric_end == '\0' && errno == 0;

  if (cmd1 == 'A' && command_len == 2 && (cmd2 == '0' || cmd2 == '1')) {
    settings.autostart = cmd2 == '1';
    LOGln("A%d", settings.autostart);
    return;
  }
  if (strcmp(command, "Li") == 0 || strcmp(command, "LI") == 0 || strcmp(command, "Lir") == 0) {
    if (command_len == 2) settings.i2cClock = cmd2 == 'I' ? 400000 : 100000;
    requestI2cRecovery();
    LOGln("I2C recovery requested at %lu Hz", (unsigned long)settings.i2cClock);
    return;
  }
  if (strncmp(command, "Oc", 2) == 0) {
    if (command_len == 2) LOGln("Oc%u", settings.oledContrast);
    else if (numeric_valid && value >= 0 && value <= 255) {
      settings.oledContrast = value;
      applyPanelSettings();
      LOGln("Oc%u", settings.oledContrast);
    } else LOGE("Usage: Oc0..255");
    return;
  }

  if (cmd1 == 'L' && ((cmd2 == 's' || cmd2 == 'b') && command_len >= 3)) {
    const bool bluetooth = cmd2 == 'b';
    const char op = command[2];
    auto& link = bluetooth ? bleOutput : usbOutput;
    if (op == 's' && command_len == 3) { printLinkStatus(bluetooth); return; }
    if (op == 'r' && command_len == 3) { printLinkRate(bluetooth); return; }
    if (op == 'a' || op == 'u') {
      if (command_len > 3) {
        errno = 0;
        const long n = strtol(command + 3, &numeric_end, 10);
        const long low = op == 'a' ? 1 : 500;
        const long high = op == 'a' ? 255 : 4000000;
        if (command[3] == ' ' || command[3] == '\t' || *numeric_end || errno || n < low || n > high) {
          LOGE("L%c%c expects %ld..%ld", cmd2, op, low, high);
          return;
        }
        if (op == 'a') {
          (bluetooth ? settings.bleDecimation : settings.usbDecimation) = n;
          link.decimation = n;
          link.phase = 0;
        } else {
          (bluetooth ? settings.bleThroughput : settings.usbThroughput) = n;
          link.throughput = n;
        }
      }
      LOGln("L%c%c%lu", cmd2, op, op == 'a' ? (unsigned long)link.decimation : (unsigned long)link.throughput);
      return;
    }
    if (bluetooth && op == 'n') {
      const char* name = &command[3];
      const size_t length = strlen(name);
      if (!validBleName(name, length)) { LOGE("Usage: Lbn<printable ASCII name>"); return; }
      strlcpy(ble_name, name, sizeof(ble_name));
      if (length > BLE_NAME_MAX) LOGW("BLE name shortened to '%s'", ble_name);
      LOGln("Lbn%s (next radio start)", ble_name);
      return;
    }
    if (bluetooth && (op == 'm' || op == 'p')) {
      errno = 0;
      const long n = strtol(command + 3, &numeric_end, 10);
      const bool defaultPower = strcmp(command, "Lbpd") == 0;
      if (!defaultPower && (command_len == 3 || command[3] == ' ' || command[3] == '\t' || *numeric_end || errno ||
          (op == 'm' ? (n < 0 || n > 3) : (n < BLE_PWR_MIN || n > BLE_PWR_MAX)))) {
        LOGE("Usage: Lbm0..3, Lbp%d..%d or Lbpd", BLE_PWR_MIN, BLE_PWR_MAX);
        return;
      }
      if (op == 'm') {
        if (ble_on && activeBleMode != n)
          scheduleRadio(LifecycleAction::RestartBle, settings, appliedSettings, measurement_running, false);
        ble_mode = n;
        LOGln("Lbm%u (%s)%s", ble_mode, bleModeName(ble_mode),
              lifecycleAction == LifecycleAction::RestartBle ? ", reconnect after restart" : "");
      } else {
        if (defaultPower) {
          if (ble_on && activeBlePower != BLE_PWR_AUTO)
            scheduleRadio(LifecycleAction::RestartBle, settings, appliedSettings, measurement_running, false);
          ble_pwr = BLE_PWR_AUTO;
          LOGln("Lbpd%s", lifecycleAction == LifecycleAction::RestartBle ? ", reconnect after restart" : "");
        } else if (!ble_on || NimBLEDevice::setPower(n, PWR_ALL)) {
          ble_pwr = n;
          if (ble_on) activeBlePower = ble_pwr;
          LOGln("Lbp%d", ble_pwr);
        } else LOGE("BLE rejected power %ld dBm", n);
      }
      return;
    }
  }
  if (cmd1 == 'L' && cmd2 == 's' && numeric_valid && value >= 9600 && value <= 2000000) {
    settings.hostBaud = value;
    LOGln("Ls%lu at next boot; native USB CDC ignores baud", (unsigned long)settings.hostBaud);
    return;
  }
  if (strcmp(command, "LB") == 0 || strcmp(command, "Lb") == 0) {
    const Settings previous = settings;
    ble_en = cmd2 == 'B';
    if (ble_en != ble_on)
      scheduleRadio(ble_en ? LifecycleAction::StartBle : LifecycleAction::StopBle,
                    previous, appliedSettings, measurement_running, false);
    LOGln("BLE %s; Ps saves the boot setting", ble_en ? "start requested" : "stop requested");
    return;
  }

  // Data reporting output commands
  if (cmd1 == 'z') {
    if (command_len != 2U) {
      LOGE("Data reporting commands must be exactly two characters");
      return;
    }
    switch (cmd2) {
      case 's':
        data_output_mask &= static_cast<uint8_t>(~DATA_OUT_SERIAL);
        break;

      case 'b':
        data_output_mask &= static_cast<uint8_t>(~DATA_OUT_BLE);
        break;

      case 'a':
        data_output_mask = 0U;
        break;

      case 'S':
        data_output_mask = (data_reporting ? data_output_mask : 0) | DATA_OUT_SERIAL;
        data_reporting = true;
        break;

      case 'B':
        data_output_mask = (data_reporting ? data_output_mask : 0) | DATA_OUT_BLE;
        data_reporting = true;
        break;

      case 'A':
        data_output_mask = DATA_OUT_ALL;
        data_reporting = true;
        break;

      default:
        LOGE("Unknown data reporting command");
        return;
    }
    if (data_output_mask == 0U) {
      data_reporting = false;
    }
    printDataOutputSettings();
    return;
  }

  // Log level commands
  if (cmd1 == 'l') {
    if (!numeric_valid || value < LOG_LEVEL_DEBUG || value > LOG_LEVEL_NONE) {
      LOGE("Log level must be 0-5 (debug, info, warn, error, critical, none)");
      return;
    }
    logSetLevel(static_cast<int>(value));
    LOGln("l%ld", value);
    return;
  }

  // External BIOZ scan calibration commands
  if (cmd1 == 'K') {
    switch (cmd2) {
      case 'p':  // Print scan calibration
        if (command_len != 2U) {
          LOGE("Kp does not take an argument");
          break;
        }
        printBiozScanCalibrationSettings();
        LOGln("  Reliability: 3=validated, 2=boundary, 1=questionable, 0=outside");
        break;

      case 'e':  // Enable/disable correction
        if (!numeric_valid) {
          LOGE("Ke requires an integer argument");
          break;
        }
        if (value == 0 || value == 1) {
          bioz_scan_cal_enabled = (value == 1);
          LOG("BIOZ scan correction: ");
          LOGln(bioz_scan_cal_enabled ? "ON" : "OFF");
        } else {
          LOGE("BIOZ scan correction enable must be 0 or 1");
        }
        break;

      case 'g':  // Global K in ppm, e.g. Kg1250650 -> 1.25065
        if (!numeric_valid) {
          LOGE("Kg requires an integer argument");
          break;
        }
        if (value >= 500000 && value <= 2000000) {
          bioz_scan_cal_global_k = static_cast<float>(value) / 1000000.0f;
          LOG("BIOZ scan global K set to: ");
          LOGln("%.6f", bioz_scan_cal_global_k);
        } else {
          LOGE("BIOZ scan global K ppm must be 500000-2000000");
        }
        break;

      case 'r':  // Reset runtime calibration defaults
        if (command_len != 2U) {
          LOGE("Kr does not take an argument");
          break;
        }
        bioz_scan_cal_enabled = false;
        bioz_scan_cal_global_k = BIOZ_SCAN_CAL_DEFAULT_GLOBAL_K;
        LOGln("BIOZ scan calibration reset to runtime defaults");
        printBiozScanCalibrationSettings();
        break;

      default:
        LOGE("Unknown BIOZ scan calibration command");
        break;
    }
    return;
  }

  // Non-volatile preferences commands. These store semantic sketch settings,
  // not raw AFE register snapshots.
  if (cmd1 == 'P') {
    if (command_len != 2U) {
      LOGE("Preferences commands must be exactly two characters");
      return;
    }
    switch (cmd2) {
      case 's':
        if (savePreferencesProfile()) LOGln("Profile saved");
        else LOGE("Profile save failed");
        break;
      case 'l':
      case 'd': {
        Settings saved;
        const ProfileState state = readProfile(saved);
        if (state == ProfileState::Current || state == ProfileState::Legacy) {
          if (cmd2 == 'l') requestLiveProfile(saved);
          else {
            LOGln("Saved profile (%s)", state == ProfileState::Legacy ? "legacy" : "version 2");
            printProfileSettings(saved);
          }
        } else if (cmd2 == 'd') {
          LOGln("%s", state == ProfileState::Missing ? "No saved profile" : "Saved profile invalid or unsupported");
        } else LOGE("%s", state == ProfileState::Missing ? "No saved profile" : "Saved profile invalid or unsupported");
        break;
      }
      case 'c':
        if (clearPreferencesProfile()) LOGln("Saved profile cleared");
        else LOGE("Profile clear failed");
        break;
      case 'r': requestLiveProfile(Settings{}); break;
      default: LOGE("Unknown preferences command"); break;
    }
    return;
  }

  if (cmd1 == 'm') {
    if (command_len != 2 || cmd2 < '0' || cmd2 > '8') {
      LOGE("Usage: m0..8");
      return;
    }
    Settings candidate = settings;
    candidate.current_mode = static_cast<OperationMode>(cmd2 - '0');
    if (applyConfiguration(candidate, false)) LOGln("m%d %s", current_mode, getModeName(current_mode));
    return;
  }

  if (strcmp(command, "Es") == 0) {
    LOGln("Es%u Eg%u Ee%u Er%u El%u Eh%u En%u Eq%.0f", ecg_speed, ecg_gain, ecg_threeleads ? 3 : 2,
          ecg_rtor, ecg_lpf, ecg_hpf, ecg_notch, ecg_notch_q);
    printAppliedEcgSummary();
    return;
  }
  if (strcmp(command, "Bs") == 0) {
    LOGln("Bs%u Bg%u Ba%u Bd%u Bh%u Bf%lu Bc%lu Bp%.0f Bw%u Bl%u Bo%u", bioz_speed,
          bioz_gain, bioz_ahpf, bioz_dlpf, bioz_dhpf, (unsigned long)bioz_frequency,
          (unsigned long)bioz_current, bioz_phase, bioz_fourleads ? 4 : 2, bioz_leadbias, bioz_leadsoffdetect);
    printAppliedBiozSummary();
    return;
  }

  // ECG commands
  if (cmd1 == 'E') {
    if (strchr("sglhernq", cmd2) != nullptr && !numeric_valid) {
      LOGE("ECG setting requires an integer argument");
      return;
    }
    switch (cmd2) {
      case 's':  // ECG speed
        if (value >= 0 && value <= 2) {
          ecg_speed = value;
          LOG("ECG speed requested: ~");
          LOG("%.0f", requestedEcgSamplingRateSps(ecg_speed));
          LOG(" sps (selector ");
          LOG("%u", ecg_speed);
          LOGln(")");
        } else {
          LOGE("ECG speed must be 0-2");
        }
        break;

      case 'g':  // ECG gain
        if (value >= 0 && value <= 3) {
          ecg_gain = value;
          LOG("ECG gain requested: ");
          LOG("%d", 20 << ecg_gain);
          LOG(" V/V (selector ");
          LOG("%u", ecg_gain);
          LOGln(")");
        } else {
          LOGE("ECG gain must be 0-3");
        }
        break;

      case 'l':  // ECG digital LPF
        if ((value >= 0 && value <= 3) || value == 255) {
          ecg_lpf = static_cast<uint8_t>(value);
          LOG("ECG digital LPF requested: ");
          if (ecg_lpf == ECG_FILTER_AUTO) {
            LOG("auto (");
            printHzOrBypass(requestedEcgLpfHz(defaultEcgLpfSelector(current_mode, ecg_speed)), 0U);
            LOGln(")");
          } else {
            printHzOrBypass(requestedEcgLpfHz(ecg_lpf), 0U);
            LOGln("");
          }
        } else {
          LOGE("ECG digital LPF must be 0-3 or 255 (auto)");
        }
        break;

      case 'h':  // ECG digital HPF
        if ((value >= 0 && value <= 1) || value == 255) {
          ecg_hpf = static_cast<uint8_t>(value);
          LOG("ECG digital HPF requested: ");
          if (ecg_hpf == ECG_FILTER_AUTO) {
            LOG("auto (");
            printHzOrBypass(requestedEcgHpfHz(defaultEcgHpfSelector(current_mode)), 2U);
            LOGln(")");
          } else {
            printHzOrBypass(requestedEcgHpfHz(ecg_hpf), 2U);
            LOGln("");
          }
        } else {
          LOGE("ECG digital HPF must be 0-1 or 255 (auto)");
        }
        break;

      case 'e':  // ECG leads
        if (value == 2 || value == 3) {
          ecg_threeleads = (value == 3);
          LOG("ECG leads requested: ");
          LOGln("%s", ecg_threeleads ? "3-lead" : "2-lead");
        } else {
          LOGE("ECG leads must be 2 or 3");
        }
        break;

      case 'r':  // ECG R-to-R
        if (value == 0 || value == 1) {
          ecg_rtor = (value == 1);
          LOG("ECG R-to-R requested: ");
          LOGln("%s", onOffLabel(ecg_rtor));
        } else {
          LOGE("ECG R-to-R must be 0 or 1");
        }
        break;

      case 'n':  // ECG notch
        if (value == 0 || value == 50 || value == 60) {
          ecg_notch = static_cast<uint8_t>(value);
          LOG("ECG notch requested: ");
          LOGln(ecgNotchLabel());
        } else {
          LOGE("ECG notch must be 0, 50, or 60");
        }
        break;

      case 'q':  // ECG notch Q
        if (value >= 1 && value <= 100) {
          ecg_notch_q = static_cast<float>(value);
          LOG("ECG notch Q requested: ");
          LOGln("%.1f", ecg_notch_q);
        } else {
          LOGE("ECG notch Q must be 1-100");
        }
        break;

      default:
        LOGE("Unknown ECG command");
        break;
    }
    return;
  }

  // BIOZ commands
  if (cmd1 == 'B') {
    if (cmd2 == 'c' && scan_human_safe && numeric_valid && value > scan_max_current_nA) {
      LOGE("Current exceeds the active scan preset limit of %ld nA", (long)scan_max_current_nA);
      return;
    }
    if (strchr("sgadhfcplow", cmd2) != nullptr && !numeric_valid) {
      LOGE("BIOZ setting requires an integer argument");
      return;
    }
    switch (cmd2) {
      case 's':  // BIOZ speed
        if (value >= 0 && value <= 1) {
          bioz_speed = value;
          LOG("BIOZ speed requested: ~");
          LOG("%.0f", requestedBiozSamplingRateSps(bioz_speed));
          LOG(" sps (selector ");
          LOG("%u", bioz_speed);
          LOGln(")");
        } else {
          LOGE("BIOZ speed must be 0-1");
        }
        break;

      case 'g':  // BIOZ gain
        if (value >= 0 && value <= 3) {
          bioz_gain = value;
          LOG("BIOZ gain requested: ");
          LOG("%d", 10 * (1 << bioz_gain));
          LOG(" V/V (selector ");
          LOG("%u", bioz_gain);
          LOGln(")");
        } else {
          LOGE("BIOZ gain must be 0-3");
        }
        break;

      case 'a':  // BIOZ analog HPF
        if (current_mode == MODE_BIOZ_CAL) {
          LOGln("BIOZ signal calibration forces AHPF bypass; command ignored in m5.");
          break;
        }
        if (value >= 0 && value <= 7) {
          bioz_ahpf = value;
          LOG("BIOZ analog HPF requested: ");
          printHzOrBypass(requestedBiozAhpfHz(bioz_ahpf), 0U);
          LOG(" (selector ");
          LOG("%u", bioz_ahpf);
          LOGln(")");
        } else {
          LOGE("BIOZ analog HPF must be 0-7");
        }
        break;

      case 'd':  // BIOZ digital LPF
        if (current_mode == MODE_BIOZ_CAL) {
          LOGln("BIOZ signal calibration forces DLPF bypass; command ignored in m5.");
          break;
        }
        if (value >= 0 && value <= 3) {
          bioz_dlpf = value;
          LOG("BIOZ digital LPF requested: ");
          printHzOrBypass(requestedBiozDlpfHz(bioz_dlpf), 0U);
          LOG(" (selector ");
          LOG("%u", bioz_dlpf);
          LOGln(")");
        } else {
          LOGE("BIOZ digital LPF must be 0-3");
        }
        break;

      case 'h':  // BIOZ digital HPF
        if (current_mode == MODE_BIOZ_CAL) {
          LOGln("BIOZ signal calibration forces DHPF bypass; command ignored in m5.");
          break;
        }
        if (value >= 0 && value <= 3) {
          bioz_dhpf = value;
          LOG("BIOZ digital HPF requested: ");
          printHzOrBypass(requestedBiozDhpfHz(bioz_dhpf), 2U);
          LOG(" (selector ");
          LOG("%u", bioz_dhpf);
          LOGln(")");
        } else {
          LOGE("BIOZ digital HPF must be 0-3");
        }
        break;

      case 'f':  // BIOZ frequency
        if (value >= 125 && value <= 128000) {
          bioz_frequency = value;
          LOG("BIOZ frequency requested: ");
          LOG("%ld", value);
          LOGln(" Hz");
        } else {
          LOGE("BIOZ frequency must be 125-128000 Hz");
        }
        break;

      case 'c':  // BIOZ current
        if (value >= 0 && value <= 96000) {
          bioz_current = value;
          LOG("BIOZ current requested: ");
          LOG("%ld", value);
          LOGln(" nA");
        } else {
          LOGE("BIOZ current must be 0-96000 nA");
        }
        break;

      case 'p':  // BIOZ phase
        if (value < -360 || value > 360) { LOGE("BIOZ phase must be -360..360 degrees"); break; }
        bioz_phase = value;
        LOG("BIOZ phase requested: ");
        LOG("%ld", value);
        LOGln(" deg");
        break;

      case 'l':  // BIOZ lead bias
        if (value == 0 || value == 1) {
          bioz_leadbias = (value == 1);
          LOG("BIOZ lead bias requested: ");
          LOGln("%s", onOffLabel(bioz_leadbias));
        } else {
          LOGE("BIOZ lead bias must be 0 or 1");
        }
        break;

      case 'o':  // BIOZ lead-off detect
        if (value == 0 || value == 1) {
          bioz_leadsoffdetect = (value == 1);
          LOG("BIOZ lead-off detect requested: ");
          LOGln("%s", onOffLabel(bioz_leadsoffdetect));
        } else {
          LOGE("BIOZ lead-off must be 0 or 1");
        }
        break;

      case 'w':  // BIOZ wires
        if (value == 2 || value == 4) {
          bioz_fourleads = (value == 4);
          LOG("BIOZ wiring requested: ");
          LOGln("%s", bioz_fourleads ? "4-wire" : "2-wire");
        } else {
          LOGE("BIOZ wires must be 2 or 4");
        }
        break;

      default:
        LOGE("Unknown BIOZ command");
        break;
    }
    return;
  }

  // Scan commands
  if (cmd1 == 'S') {
    if (strchr("afriphvxtcmoy", cmd2) != nullptr && !numeric_valid) {
      LOGE("Scan setting requires an integer argument");
      return;
    }
    switch (cmd2) {
      case 'a':  // Scan averages
        if (value >= 1 && value <= 8) {
          scan_avg = value;
          LOG("Scan averages requested: ");
          LOGln("%ld", value);
        } else {
          LOGE("Scan averages must be 1-8");
        }
        break;

      case 'f':  // Scan fast mode
        if (value == 0 || value == 1) {
          scan_fast = (value == 1);
          LOG("Scan speed requested: ");
          LOGln("%s", scan_fast ? "~64 sps BIOZ" : "~32 sps BIOZ");
        } else {
          LOGE("Scan fast mode must be 0 or 1");
        }
        break;

      case 'r':  // Scan full range
        if (value == 0 || value == 1) {
          scan_fullrange = (value == 1);
          LOG("Scan range requested: ");
          LOGln("%s", scan_fullrange ? "128 kHz down to 125 Hz" : "128 kHz down to 1 kHz");
        } else {
          LOGE("Scan full range must be 0 or 1");
        }
        break;

      case 'i':  // Scan internal resistor
        if (value == 0 || value == 1) {
          scan_internal = (value == 1);
          LOG("Scan source requested: ");
          LOGln("%s", scan_internal ? "INTERNAL RESISTOR" : "EXTERNAL ELECTRODES");
        } else {
          LOGE("Scan source must be 0 or 1");
        }
        break;

      case 'p':  // Scan phase range
        if (value == 0 || value == 1) {
          scan_phase_range = (value == 1) ? BIOZ_SCAN_PHASE_REDUCED : BIOZ_SCAN_PHASE_FULL;
          LOG("Scan phase range requested: ");
          LOGln("%s", scanPhaseRangeLabel(scan_phase_range));
        } else {
          LOGE("Scan phase range must be 0 (full) or 1 (reduced)");
        }
        break;

      case 'h':  // Scan AHPF mode
        if (value >= 0 && value <= 2) {
          scan_ahpf_mode = static_cast<BIOZScanAHPFMode>(value);
          if ((scan_ahpf_mode != BIOZ_SCAN_AHPF_FIXED) || (scan_fixed_ahpf != 1U)) {
            scan_human_safe = false;
          }
          LOG("Scan AHPF mode requested: ");
          LOGln("%s", scanAhpfModeLabel(scan_ahpf_mode));
        } else {
          LOGE("Scan AHPF mode must be 0 (dynamic), 1 (fixed), or 2 (bypass)");
        }
        break;

      case 'v':  // Scan fixed AHPF selector
        if (value >= 0 && value <= 7) {
          scan_fixed_ahpf = static_cast<uint8_t>(value);
          if ((scan_ahpf_mode != BIOZ_SCAN_AHPF_FIXED) || (scan_fixed_ahpf != 1U)) {
            scan_human_safe = false;
          }
          LOG("Scan fixed AHPF requested: ");
          LOGln("%s", scanAhpfOverrideLabel(scan_fixed_ahpf));
        } else {
          LOGE("Scan fixed AHPF must be 0-7");
        }
        break;

      case 'x':  // Scan internal BIST AHPF override
        if ((value >= 0 && value <= 7) || value == 255) {
          scan_internal_bist_ahpf = static_cast<uint8_t>(value);
          LOG("Scan internal AHPF requested: ");
          LOGln("%s", scanAhpfOverrideLabel(scan_internal_bist_ahpf));
        } else {
          LOGE("Scan internal AHPF must be 255 (dynamic) or 0-7");
        }
        break;

      case 't':  // Scan settle samples
        if (value >= 1 && value <= 64) {
          scan_settle_samples = static_cast<uint8_t>(value);
          if (scan_current_change_settle_samples < scan_settle_samples) {
            scan_current_change_settle_samples = scan_settle_samples;
          }
          LOG("Scan settle requested: ");
          LOG("%u", scan_settle_samples);
          LOGln(" samples");
        } else {
          LOGE("Scan settle must be 1-64 samples");
        }
        break;

      case 'c':  // Scan current-change settle samples
        if (value >= 1 && value <= 64) {
          scan_current_change_settle_samples = static_cast<uint8_t>(value);
          if (scan_current_change_settle_samples < scan_settle_samples) {
            scan_current_change_settle_samples = scan_settle_samples;
          }
          LOG("Scan current-change settle requested: ");
          LOG("%u", scan_current_change_settle_samples);
          LOGln(" samples");
        } else {
          LOGE("Scan current-change settle must be 1-64 samples");
        }
        break;

      case 'm':  // Scan maximum current
        if (value >= 55 && value <= 96000) {
          scan_max_current_nA = value;
          if (bioz_current > static_cast<uint32_t>(scan_max_current_nA)) {
            bioz_current = static_cast<uint32_t>(scan_max_current_nA);
          }
          if (scan_max_current_nA != 8000 || scan_autorange_enable) {
            scan_human_safe = false;
          }
          LOG("Scan max current requested: ");
          LOG("%ld", static_cast<long>(scan_max_current_nA));
          LOGln(" nA");
        } else {
          LOGE("Scan max current must be 55-96000 nA");
        }
        break;

      case 'o':  // Scan autorange enable
        if (value == 0 || value == 1) {
          scan_autorange_enable = (value == 1);
          if (scan_autorange_enable || scan_max_current_nA != 8000) {
            scan_human_safe = false;
          }
          LOG("Scan autorange requested: ");
          LOGln("%s", scan_autorange_enable ? "ON" : "OFF");
        } else {
          LOGE("Scan autorange must be 0 or 1");
        }
        break;

      case 'y':  // Human-safe scan preset
        if (value == 0 || value == 1) {
          if (value == 1) {
            applyHumanSafeScanPreset();
            LOGln("Human-safe BIOZ scan preset ON: external, 4-wire, reduced phase, fast, fixed 150 Hz AHPF, 8 uA max, autorange OFF");
          } else {
            scan_human_safe = false;
            scan_max_current_nA = 96000;
            scan_autorange_enable = true;
            LOGln("Human-safe BIOZ scan preset OFF: scan max current 96000 nA, autorange ON");
          }
        } else {
          LOGE("Human-safe scan preset must be 0 or 1");
        }
        break;

      default:
        LOGE("Unknown Scan command");
        break;
    }
    return;
  }

  // Calibration commands
  if (cmd1 == 'C') {
    if (strchr("rmfeb", cmd2) != nullptr && !numeric_valid) {
      LOGE("Calibration setting requires an integer argument");
      return;
    }
    switch (cmd2) {
      case 'r':  // Calibration resistor
        if (value > 0 && value <= 100000) {
          cal_resistance = value;
          LOG("Calibration resistor requested: ");
          LOG("%ld", value);
          LOGln(" Ohm");
        } else {
          LOGE("Calibration resistor must be 1-100000 Ohm");
        }
        break;

      case 'm':  // Calibration modulation
        if (value >= 0 && value <= 3) {
          cal_modulation = value;
          LOG("Calibration modulation requested: ");
          if (cal_modulation == 0U) {
            LOGln("DC only");
          } else {
            LOG("%.1f", requestedCalibrationModulationOhm(cal_resistance, cal_modulation));
            LOG(" Ohm step (selector ");
            LOG("%u", cal_modulation);
            LOGln(")");
          }
        } else {
          LOGE("Calibration modulation must be 0-3");
        }
        break;

      case 'f':  // Calibration modulation frequency
        if (value >= 0 && value <= 4) {
          cal_mod_freq = value;
          LOG("Calibration modulation frequency requested: ");
          LOG("%.4f", requestedCalibrationModulationFrequencyHz(cal_mod_freq));
          LOG(" Hz (selector ");
          LOG("%u", cal_mod_freq);
          LOGln(")");
        } else {
          LOGE("Calibration mod frequency must be 0-4");
        }
        break;

      case 'e':  // ECG signal calibration mode
        if (value == 0 || value == 1) {
          ecg_cal_unipolar = (value == 1);
          LOG("ECG signal calibration mode requested: ");
          LOGln("%s", calSignalModeLabel(ecg_cal_unipolar));
        } else {
          LOGE("ECG signal calibration mode must be 0 (bipolar) or 1 (unipolar)");
        }
        break;

      case 'b':  // BIOZ signal calibration mode
        if (value == 0 || value == 1) {
          bioz_cal_unipolar = (value == 1);
          LOG("BIOZ signal calibration mode requested: ");
          LOGln("%s", calSignalModeLabel(bioz_cal_unipolar));
        } else {
          LOGE("BIOZ signal calibration mode must be 0 (bipolar) or 1 (unipolar)");
        }
        break;

      default:
        LOGE("Unknown Calibration command");
        break;
    }
    return;
  }

  LOGE("Unknown command");
}

void processCommand(const char* input_buff, CommandSource source) {
  if (input_buff == nullptr) return;

  while (*input_buff == ' ' || *input_buff == '\t') {
    input_buff++;
  }

  char command_buff[128];
  size_t len = strnlen(input_buff, sizeof(command_buff) - 1U);
  memcpy(command_buff, input_buff, len);
  command_buff[len] = '\0';
  while (len > 0U && (command_buff[len - 1U] == ' ' || command_buff[len - 1U] == '\t')) {
    command_buff[--len] = '\0';
  }

  if (len == 0U) return;  // Empty command

  const bool query = (len == 1 && strchr("?simlHAhrtpEB", command_buff[0])) ||
                     strcmp(command_buff, "Pd") == 0 || strcmp(command_buff, "Kp") == 0 ||
                     strcmp(command_buff, "Oc") == 0 || strcmp(command_buff, "Es") == 0 ||
                     strcmp(command_buff, "Bs") == 0 ||
                     (len == 3 && command_buff[0] == 'L' && strchr("sb", command_buff[1]) &&
                      strchr("srau", command_buff[2]));
  // Driver log output stays on its USB diagnostic sink. Command replies use
  // their own Print destination and are admitted to the queue as one block.
  commandReply.reset(query ? "[#] " : "[INFO] ");
  replyDestination = &commandReply;
  replyLevel = query ? -1 : LOG_LEVEL_INFO;
  if (len == 1) handleGeneralCommand(command_buff[0]);
  else handleParameterCommand(command_buff);
  replyDestination = nullptr;

  commandReply.finish();
  auto& link = source == CommandSource::Ble ? bleOutput : usbOutput;
  if (commandReply.overflow ||
      !link.add(commandReply.bytes, commandReply.length, link.queue.capacity())) {
    ++link.repliesDropped;
  }
}

void serviceCommands(Stream& stream, LineReader<128>& reader, char* line, CommandSource source, LinkOutput& link) {
  if (link.availableRoom() < kReplyCapacity) return;
  const auto result = reader.pollResult(stream, line, 128, 64);
  if (result == LineReader<128>::Result::Line) processCommand(line, source);
  if (result == LineReader<128>::Result::Rejected && logGetLevel() <= LOG_LEVEL_ERROR) {
    constexpr char error[] = "[ERROR] Invalid or oversized command\r\n";
    if (!link.add(error, sizeof(error) - 1, link.queue.capacity())) ++link.repliesDropped;
  }
}

// Display Data
//////////////////////////////////////////////////////////////////////////////////////////////

void printSpectrum(const ImpedanceSpectrum& spectrum) {
  unsigned acceptedBins = 0;
  for (uint8_t i = 0; i < MAX30001_BIOZ_NUM_FREQUENCIES; ++i) {
    if (spectrum.frequency[i] > 0 && (isfinite(spectrum.magnitude[i]) || isfinite(spectrum.phase[i]))) ++acceptedBins;
  }
  spectrumBins += acceptedBins;
  if (!data_reporting) return;
  char exportText[2048];
  size_t length = 0;
  unsigned bins = 0;
  const bool corrected = appliedSettings.bioz_scan_cal_enabled && !appliedSettings.scan_internal;
  for (uint8_t i = 0; i < MAX30001_BIOZ_NUM_FREQUENCIES; ++i) {
    if (spectrum.frequency[i] <= 0.0f || (!isfinite(spectrum.magnitude[i]) && !isfinite(spectrum.phase[i]))) continue;
    const float magnitude = corrected && appliedSettings.bioz_scan_cal_global_k > 0.0f
                              ? spectrum.magnitude[i] * appliedSettings.bioz_scan_cal_global_k : spectrum.magnitude[i];
    const int n = corrected
      ? snprintf(exportText + length, sizeof(exportText) - length, "%.1f,%.3f,%.3f,%u\r\n",
                 spectrum.frequency[i], magnitude, spectrum.phase[i],
                 biozScanReliabilityScore(spectrum.frequency[i], magnitude, spectrum.phase[i]))
      : snprintf(exportText + length, sizeof(exportText) - length, "%.1f,%.3f,%.3f\r\n",
                 spectrum.frequency[i], magnitude, spectrum.phase[i]);
    if (n < 0 || static_cast<size_t>(n) >= sizeof(exportText) - length) {
      length = sizeof(exportText);
      break;
    }
    length += n;
    ++bins;
  }
  constexpr char complete[] = "[#] BIOZ scan complete\r\n";
  const bool valid = bins && length + sizeof(complete) <= sizeof(exportText);
  if (valid) {
    memcpy(exportText + length, complete, sizeof(complete) - 1);
    length += sizeof(complete) - 1;
  } else {
    ++formatterDrops;
  }
  for (auto* link : {&usbOutput, &bleOutput}) {
    const bool bluetooth = link == &bleOutput;
    if (!(data_output_mask & (bluetooth ? DATA_OUT_BLE : DATA_OUT_SERIAL))) continue;
    const bool ready = bluetooth ? (ble_on && ble.isSubscribed() && !bleClosingPeer) : usbSessionSeen;
    if (!valid || !ready || link->spectrumPending || link->spectrumInLibrary ||
        !link->add(exportText, length, kTelemetryBacklog)) {
      ++link->spectraLost;
      link->recordsDropped += acceptedBins;
    } else {
      link->spectrumEnd = link->accepted + link->queue.available();
      link->spectrumPending = true;
    }
  }
}

// Serial Output (Ring Buffer)
//////////////////////////////////////////////////////////////////////////////////////////////
// These are used to queue data for serial output, so that the main loop can
// continue processing data without blocking on Serial.write().

bool serialBufferWriteChar(char c) {
  if (serial_line_len >= sizeof(serial_line_buff)) {
    serialLineOverflow = true;
    return false;
  }
  serial_line_buff[serial_line_len++] = c;
  return true;
}

bool serialBufferWrite(const char* text) {
  if (text == nullptr) {
    return true;
  }
  bool ok = true;
  while (*text != '\0') {
    ok = serialBufferWriteChar(*text++) && ok;
  }
  return ok;
}

bool serialBufferWriteFloat(float value, uint8_t decimals) {
  char text[24];
  const int length = snprintf(text, sizeof(text), "%.*f", decimals, value);
  if (length < 0 || static_cast<size_t>(length) >= sizeof(text)) {
    serialLineOverflow = true;
    return false;
  }
  return serialBufferWrite(text);
}

bool serialBufferWriteUInt(uint32_t value) {
  char text[12];
  ultoa(value, text, 10);
  return serialBufferWrite(text);
}

bool serialBufferWriteLine() {
  serialBufferWriteChar('\r');
  serialBufferWriteChar('\n');
  if (serialLineOverflow) ++formatterDrops;
  for (auto* link : {&usbOutput, &bleOutput}) {
    const bool bluetooth = link == &bleOutput;
    if (!(data_output_mask & (bluetooth ? DATA_OUT_BLE : DATA_OUT_SERIAL)) || !link->eligible()) continue;
    if (serialLineOverflow) ++link->recordsDropped;
    else if ((bluetooth ? (ble_on && ble.isSubscribed() && !bleClosingPeer) : usbSessionSeen) &&
             !link->add(serial_line_buff, serial_line_len, kTelemetryBacklog)) ++link->recordsDropped;
  }
  serial_line_len = 0;
  const bool ok = !serialLineOverflow;
  serialLineOverflow = false;
  return ok;
}

void drainRtorToPending(bool keep_for_ecg_line) {
  float value = 0.0f;
  while (RTOR_data.available() > 0) {
    RTOR_data.pop(value);
    rtor_seen_count++;
    if (value > 0.0f) {
      hr_bpm = 60000.0f / value;
      hr_last_ms = millis() | 1U;   // never 0
    }
    if (keep_for_ecg_line) {
      if (pending_rtor_count < MAX_PENDING_RTOR) {
        pending_rtor_ms[pending_rtor_count++] = value;
      } else {
        rtor_dropped_count++;
      }
    }
  }
}

bool appendPendingRtorToSerialLine() {
  if (pending_rtor_count == 0U) {
    return false;
  }

  bool wrote = false;
  serialBufferWrite("RR [ms]: ");
  for (uint8_t i = 0U; i < pending_rtor_count; i++) {
    serialBufferWriteFloat(pending_rtor_ms[i], 1U);
    serialBufferWriteChar(' ');
  }

  serialBufferWrite("HR [bpm]: ");
  for (uint8_t i = 0U; i < pending_rtor_count; i++) {
    if (pending_rtor_ms[i] > 0.0f) {
      serialBufferWriteFloat(60000.0f / pending_rtor_ms[i], 1U);
      serialBufferWriteChar(' ');
    }
  }

  pending_rtor_count = 0U;
  wrote = true;
  return wrote;
}

void resetUsbOutput() {
  usbOutput.reset();
  usbDiagnostics.reset();
  serial_lr.reset();
}

void serviceLinkSessions() {
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE == 1
  usbBusPresent = static_cast<bool>(Serial) || Serial.isPlugged();
#elif ARDUINO_USB_CDC_ON_BOOT
  usbBusPresent = static_cast<bool>(USB) || static_cast<bool>(Serial);
  const uint32_t mount = usbMountGeneration.load();
  if (mount != handledUsbMount) {
    if (handledUsbMount || usbSessionSeen) resetUsbOutput();
    handledUsbMount = mount;
  }
#else
  usbBusPresent = true;
#endif
  if (usbBusPresent) {
    usbDetachPending = false;
    usbSessionSeen = true;
  } else if (usbSessionSeen) {
    if (!usbDetachPending) {
      usbDetachPending = true;
      usbDetachAt = millis();
    } else if (millis() - usbDetachAt >= 100) {
      resetUsbOutput();
      usbSessionSeen = false;
    }
  }

  const uint32_t session = bleSessionChanges.load();
  if (session != handledBleSession) {
    handledBleSession = session;
    ble_lr.reset();
    bleOutput.reset();
    // Discard the prefix present at the callback boundary. A command sent
    // after the next subscription may already follow it in the RX ring.
    size_t oldBytes = bleOldRxBytes.exchange(0);
    uint8_t discarded[128];
    while (oldBytes) {
      const int n = ble.read(discarded, min(oldBytes, sizeof(discarded)));
      if (n <= 0) break;
      oldBytes -= n;
    }
    if (ble_on && bleUnsubscribed.exchange(false)) {
      ble.discardPendingTx();
      if (ble.isConnected() && !bleClosingPeer) {
        bleClosingPeer = true;
        blePeerCloseMs = millis();
        bleCloseReported = false;
        if (!ble.disconnectClient()) lastBleFailure = "peer disconnect request";
      }
    }
  }
  if (bleClosingPeer) {
    if (!ble_on || !ble.isConnected()) bleClosingPeer = false;
    else if (!bleCloseReported && millis() - blePeerCloseMs >= 250) {
      bleCloseReported = true;
      lastBleFailure = "peer disconnect timed out";
      LOGW("BLE peer has not disconnected; output paused");
    }
  }
}

size_t drainSerialDataOutput(size_t max_bytes) {
  if (!usbSessionSeen || !Serial) return 0;
  const int room = Serial.availableForWrite();
  if (room <= 0) return 0;
  char chunk[SERIAL_OUTPUT_CHUNK_BYTES];
  const size_t pending = usbOutput.queue.peek(chunk, min(min(max_bytes, sizeof(chunk)), static_cast<size_t>(room)));
  if (pending == 0) return 0;
  const size_t sent = Serial.write(reinterpret_cast<const uint8_t*>(chunk), pending);
  usbOutput.retire(sent);
  return sent;
}

bool bleReady() {
  return ble_on && !bleClosingPeer && ble.isSubscribed() && handledBleSession == bleSessionChanges.load();
}

size_t drainBleDataOutput(size_t max_bytes) {
  if (!bleReady() || !ble.writeReady()) return 0;
  char chunk[SERIAL_OUTPUT_CHUNK_BYTES];
  const size_t pending = bleOutput.queue.peek(chunk, min(min(max_bytes, sizeof(chunk)), ble.writeAvailable()));
  if (pending == 0) return 0;
  const size_t sent = ble.writeNonBlocking(reinterpret_cast<const uint8_t*>(chunk), pending);
  const bool wasPending = bleOutput.spectrumPending;
  bleOutput.retire(sent);
  if (wasPending && !bleOutput.spectrumPending) {
    bleOutput.spectrumInLibrary = true;
    bleOutput.spectrumNotificationEnd = ble.getBytesTx() + ble.getTxUsed() -
                                        (bleOutput.accepted - bleOutput.spectrumEnd);
  }
  return sent;
}

const char* bleModeName(int mode) {
  static const char* const names[4] = {"Fast", "LowPower", "LongRange", "Balanced"};
  return names[mode & 3];
}

// Starts the BLE serial link: advertising and the command and data service. ble_on tells if it runs.
void bleStart() {
  if (ble_on) return;
  if (bleShutdownIncomplete) { LOGE("BLE shutdown incomplete; reboot before restarting"); return; }
  ble.setPumpMode(BLESerial::PumpMode::Polling);
  ble.setDiagnosticOutput(bleDiagnostics);
  ble.setOnClientDisconnect([](const std::string&, uint16_t) {
    bleUnsubscribed.store(false);
    bleOldRxBytes.store(ble.readAvailable());
    ++bleSessionChanges;
  });
  ble.setOnSubscribeChanged([](bool subscribed) {
    if (!subscribed) {
      bleUnsubscribed.store(true);
      bleOldRxBytes.store(ble.readAvailable());
      ++bleSessionChanges;
    }
  });
  static const BLESerial::Mode modes[4] = {BLESerial::Mode::Fast, BLESerial::Mode::LowPower, BLESerial::Mode::LongRange, BLESerial::Mode::Balanced};
  ble_on = ble.begin(modes[ble_mode], ble_name, BLESerial::Security::None);
  if (!ble_on) {
    bleShutdownIncomplete = NimBLEDevice::isInitialized();
    lastBleFailure = "begin";
    LOGE("BLESerial begin() failed");
    return;
  }
  activeBleMode = ble_mode;
  strlcpy(activeBleName, ble_name, sizeof(activeBleName));
  activeBlePower = BLE_PWR_AUTO;
  if (ble_pwr != BLE_PWR_AUTO) {
    if (NimBLEDevice::setPower(ble_pwr, PWR_ALL)) activeBlePower = ble_pwr;
    else {
      lastBleFailure = "power";
      LOGE("BLE rejected %d dBm; using mode default", ble_pwr);
    }
  }
}

// Stops the BLE serial link completely: a connected client is disconnected and the radio is switched off.
void bleStop() {
  if (!ble_on) return;
  if (ble.isConnected()) {
    ble.disconnectClient();
    const uint32_t start = millis();
    while (ble.isConnected() && millis() - start < 150) {
      serviceAcquisition();
      ble.update();
      drainSerialDataOutput(SERIAL_OUTPUT_CHUNK_BYTES);
      delay(1);
    }
  }
  ble.end();
  bleShutdownIncomplete = NimBLEDevice::isInitialized();
  ble_on = false;
  bleClosingPeer = false;
  bleUnsubscribed.store(false);
  bleOldRxBytes.store(0);
  bleOutput.reset();
  ble_lr.reset();
  handledBleSession = bleSessionChanges.load();
  if (bleShutdownIncomplete) {
    lastBleFailure = "shutdown";
    LOGE("BLE shutdown incomplete");
  }
}

void serialOutUpdate(size_t max_bytes) {
  serviceLinkSessions();
  drainSerialDataOutput(max_bytes);
  if (ble_on) {
    ble.update();
    if (bleOutput.spectrumInLibrary &&
        static_cast<int32_t>(ble.getBytesTx() - bleOutput.spectrumNotificationEnd) >= 0)
      bleOutput.spectrumInLibrary = false;
  }
  drainBleDataOutput(max_bytes);
}

void serialOutFlush(uint32_t timeout_ms) {
  const uint32_t start = millis();
  while (millis() - start < timeout_ms) {
    if ((!Serial || usbOutput.queue.available() == 0) &&
        (!bleReady() || (bleOutput.queue.available() == 0 && ble.getTxUsed() == 0))) break;
    serialOutUpdate();
    delay(1);
  }
}

void serviceLifecycle() {
  static uint32_t started = 0;
  static LifecycleAction previous = LifecycleAction::None;
  if (lifecycleAction == LifecycleAction::None) { previous = lifecycleAction; return; }
  if (previous != lifecycleAction) {
    started = millis();
    previous = lifecycleAction;
  }
  const bool usbPending = Serial && usbOutput.queue.available();
  const bool blePending = bleReady() && (bleOutput.queue.available() || ble.getTxUsed());
  if ((usbPending || blePending) && millis() - started < 250) return;
  const auto action = lifecycleAction;
  lifecycleAction = LifecycleAction::None;
  previous = lifecycleAction;
  if (action == LifecycleAction::Reboot && measurement_running) stopMeasurement();
  if (action != LifecycleAction::StartBle) bleStop();
  if (action == LifecycleAction::RestartBle || action == LifecycleAction::StartBle) bleStart();
  if (action == LifecycleAction::Reboot) {
    afe.end();
    if (EcgPanel::stopI2cTask()) EcgPanel::shutDownBus();
    ESP.restart();
  }
  const bool radioOK = !bleShutdownIncomplete &&
                       (action == LifecycleAction::StopBle || (ble_on && activeBlePower == ble_pwr));
  if (!radioOK && radioRollback.pending) {
    LOGE("BLE transition failed; restoring previous settings");
    if (ble_on) bleStop();
    if (radioRollback.restoreProfile) {
      applyConfiguration(radioRollback.applied, radioRollback.wasRunning);
      settings = radioRollback.requested;
      applyLinkSettings();
      applyPanelSettings();
    } else {
      settings = radioRollback.requested;
    }
    if (radioRollback.wasOn && !bleShutdownIncomplete) {
      const Settings requested = settings;
      ble_mode = radioRollback.activeMode;
      ble_pwr = radioRollback.activePower;
      strlcpy(ble_name, radioRollback.activeName, sizeof(ble_name));
      bleStart();
      settings = requested;
    }
  }
  radioRollback.pending = false;
}

void serviceBleWatchdog(uint32_t now) {
  static uint32_t lastProgress = 0;
  static uint32_t lastSubmitted = 0;
  const uint32_t submitted = ble_on ? ble.getBytesTx() : 0;
  if (!bleReady() || (!bleOutput.queue.available() && !ble.getTxUsed()) || submitted != lastSubmitted) {
    lastSubmitted = submitted;
    lastProgress = now;
    return;
  }
  if (now - lastProgress < BLE_STALL_MS) return;
  ++bleStallRecoveries;
  LOGW("BLE transmit stalled; closing peer");
  bleClosingPeer = true;
  blePeerCloseMs = now;
  bleCloseReported = false;
  bleOutput.reset();
  ble_lr.reset();
  ble.discardPendingTx();
  if (!ble.disconnectClient()) {
    lastBleFailure = "peer disconnect request";
    LOGE("BLE peer disconnect request failed");
  }
  lastProgress = now;
}

// Write all available data to serial output buffer
void dataToSerialBuff() {
  float value = 0.0f;
  bool printed_data = false;

  const ModeRuntimePolicy policy = getModeRuntimePolicy(current_mode);

  if (!data_reporting) { //---------------------------------

    // No reporting, just pop the data to clear the buffers

    // ECG
    while (ECG_data.available() > 0) {
      ECG_data.pop(value);
      latestEcg = applyEcgNotchFilter(value);
      ++ecgSamples;
      validEcgSample = true;
      last_ecg_data_ms = millis();
      ecg_timeout_reported = false;
      sample_count++;
    }

    // BIOZ
    if (!policy.expect_scan) {
      while (BIOZ_data.available() > 0) {
        BIOZ_data.pop(value);
        latestBioz = value;
        ++biozSamples;
        validBiozSample = true;
        last_bioz_data_ms = millis();
        bioz_timeout_reported = false;
        sample_count++;
      }
    }

    // RtoR
    if (RTOR_data.available() > 0) {
      drainRtorToPending(false);
    }


  } else { // -------------------------------

    // In combined ECG+BIOZ mode the two streams arrive at different rates
    // (ECG is 4-16x faster than BIOZ). Gate the combined print on the slowest
    // expected stream so all data lands on one line per BIOZ interrupt cycle.
    // RTOR is slower still and is held pending until the next ECG-containing
    // line. It is not used as a hard gate because waiting for a beat can
    // overflow the ECG software buffer.
    // Single-channel modes are unaffected (their only expected stream triggers).
    // BIOZ scan mode owns BIOZ_data internally until it publishes BIOZ_spectrum.

    const bool ecg_ready  = policy.expect_ecg  && (ECG_data.available()  > 0);
    const bool bioz_ready = policy.expect_bioz  && (BIOZ_data.available() > 0) && !policy.expect_scan;

    if (RTOR_data.available() > 0) {
      drainRtorToPending(policy.expect_ecg && appliedSettings.ecg_rtor);
    }

    const bool trigger_print =
      (policy.expect_ecg && policy.expect_bioz) ? bioz_ready           // combined: wait for slower BIOZ
      : policy.expect_ecg                        ? ecg_ready            // ECG-only
      : policy.expect_bioz                       ? bioz_ready           // BIOZ-only
                                                 : false;               // scan / idle

    if (trigger_print) {

      // ECG Data (all accumulated samples since last BIOZ interrupt)

      if (ecg_ready) {
        serialBufferWrite(policy.ecg_label != nullptr ? policy.ecg_label : "ECG [mV]: ");
        while (ECG_data.available() > 0) {
          ECG_data.pop(value);
          const float ecg_output = applyEcgNotchFilter(value);
          latestEcg = ecg_output;
          serialBufferWriteFloat(ecg_output, 3U);
          serialBufferWriteChar(' ');
          ++ecgSamples;
          validEcgSample = true;
          last_ecg_data_ms = millis();
          ecg_timeout_reported = false;
          sample_count++;
        }
        printed_data = true;
      }

      // BIOZ Data (all accumulated samples since last BIOZ interrupt)

      if (bioz_ready) {
        serialBufferWrite(policy.bioz_label != nullptr ? policy.bioz_label : "BIOZ [Ohm]: ");
        while (BIOZ_data.available() > 0) {
          BIOZ_data.pop(value);
          latestBioz = value;
          if (policy.bioz_raw) {
            serialBufferWriteFloat(value, 0U);
          } else {
            serialBufferWriteFloat(value, 2U);
          }
          serialBufferWriteChar(' ');
          ++biozSamples;
          validBiozSample = true;
          last_bioz_data_ms = millis();
          bioz_timeout_reported = false;
          sample_count++;
        }
        printed_data = true;
      }

      // RTOR/HR Data. Append only to ECG-containing lines so one serial line
      // remains one display timepoint for host-side plotting.
      if (policy.expect_ecg && ecg_ready) {
        if (appendPendingRtorToSerialLine()) {
          printed_data = true;
        }
      } else if (!policy.expect_ecg || !appliedSettings.ecg_rtor) {
        if (pending_rtor_count > 0U) {
          rtor_dropped_count += pending_rtor_count;
          pending_rtor_count = 0U;
        }
        printed_data = true;
      }
    }

    if (printed_data) { serialBufferWriteLine(); }

  }

  while (BIOZ_spectrum.available() > 0) {
    ImpedanceSpectrum spectrum;
    if (BIOZ_spectrum.pop(spectrum) != 1U) {
      break;
    }
    printSpectrum(spectrum);
    LOGI("BIOZ scan acquisition complete");
    stopMeasurement();
  }
}

// Display
//////////////////////////////////////////////////////////////////////////////////////////////

void applyPanelSettings() { EcgPanel::applySettings(settings.i2cClock, settings.oledContrast); }
void requestI2cRecovery() { EcgPanel::requestRecovery(settings.i2cClock); }

void setDisplayEnabled(bool enable) {
  EcgPanel::enable(enable);
  LOGln("OLED %s", enable ? "enabled" : "disabled");
}

bool externalPower(const EcgPanel::BatterySample& battery, uint32_t now) {
  if constexpr (kVbusPin >= 0) return digitalRead(kVbusPin) == HIGH;
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE == 1
  if (Serial.isPlugged()) return true;
#elif ARDUINO_USB_CDC_ON_BOOT
  if (USB) return true;
#endif
  // Without a VBUS input the charge-rate reading is only a fallback indication
  // for a power-only charger. It does not depend on a terminal being open.
  return EcgPanel::freshBattery(battery, now) && battery.rate > 0.0f;
}

void printPanelStatus() {
  const auto panel = EcgPanel::panelSnapshot();
  LOGln("I2C %lu Hz (%s), controller restarts %lu; OLED %s, gauge %s",
        (unsigned long)panel.clock, panel.controllerReady ? "open" : "failed", (unsigned long)panel.recoveries,
        !EcgPanel::enabled() ? "disabled" : panel.oledReady ? "ready" : "unavailable",
        panel.gaugeReady ? "ready" : "unavailable");
  LOGln("OLED frame bytes %lu, longest I2C service step %lu us",
        (unsigned long)panel.frameBytes, (unsigned long)panel.maxStepUs);
  LOGln("OLED failures %lu, last status %d; MAX17048 failures %lu, last status %d",
        (unsigned long)panel.oledErrors, panel.oledError, (unsigned long)panel.gaugeErrors, panel.gaugeError);
}

void printPowerStatus() {
  const auto panel = EcgPanel::panelSnapshot();
  const uint32_t now = millis();
  const char* missing = EcgPanel::batteryAvailability(panel, now);
  if (missing) LOGln("%s", missing);
  else LOGln("Battery %.2f V, %.0f %%, %+.1f %%/h, sample age %lu ms",
             panel.battery.voltage, panel.battery.percent, panel.battery.rate,
             (unsigned long)(now - panel.battery.at));
  LOGln("Cutoff %.2f V / %lu s, low-voltage wake %.2f V; external power %s (%s)",
        BATTERY_SHUTDOWN_VOLT, BATTERY_SHUTDOWN_HOLD_MS / 1000UL, BATTERY_RESTART_VOLT,
        externalPower(panel.battery, now) ? "indicated" : "not indicated",
        kVbusPin >= 0 ? "VBUS input" : "USB bus or gauge charging");
  if (sleepReportTag == 0x45434732) {
    LOGln("Last sleep: AFE GEN 0x%06lx, failures 0x%02lx (AFE/OLED/gauge/worker/BLE/rails/wake, bits 0..6)",
          (unsigned long)sleepGenReadback, (unsigned long)sleepFaults);
  }
}

void updatePanelModel() {
  static uint32_t updated = 0;
  const uint32_t now = millis();
  if (now - updated < 100 && updated != 0) return;
  updated = now;
  const auto panel = EcgPanel::panelSnapshot();
  const auto policy = getModeRuntimePolicy(current_mode);
  const bool stale = ecg_timeout_reported || bioz_timeout_reported;
  const bool valid = (policy.expect_ecg && validEcgSample) || (policy.expect_bioz && validBiozSample);
  const bool freshHr = hr_last_ms && now - hr_last_ms < HR_VALID_MS && isfinite(hr_bpm);
  const char* state = current_mode == MODE_IDLE ? "OFF" : !afeAvailable ? "ERR" :
                      !measurement_running ? "PAUSE" : stale ? "STALE" : valid ? "RUN" : "WAIT";
  char lines[4][22]{};
  MediBrickPanel::statusHeader(lines[0], getDisplayModeName(current_mode), state,
                               EcgPanel::batteryAvailability(panel, now) == nullptr, panel.battery.percent);
  MediBrickPanel::statusLinks(lines[1], static_cast<bool>(Serial),
                              bleReady() ? "RDY" : ble_on && ble.isConnected() ? "LINK" : ble_on ? "ADV" : "OFF");
  snprintf(lines[2], sizeof(lines[2]), "%s", !afeAvailable ? "AFE unavailable" :
           policy.expect_scan && measurement_running ? "BIOZ scan active" : stale ? "AFE data stale" : "MAX30001G ready");
  if (EcgPanel::freshBattery(panel.battery, now) && panel.battery.voltage >= 2.5f && panel.battery.percent < BATTERY_LOW_PERCENT)
    snprintf(lines[3], sizeof(lines[3]), "LOW BAT");
  else if (measurement_running && freshHr) snprintf(lines[3], sizeof(lines[3]), "HR %.0f bpm", hr_bpm);
  else if (measurement_running && policy.expect_bioz) snprintf(lines[3], sizeof(lines[3]), "BIOZ %.0f Hz", (float)appliedSettings.bioz_frequency);
  char details[4][22]{};
  memcpy(details[0], lines[0], sizeof(details[0]));
  if (policy.expect_scan) {
    snprintf(details[1], sizeof(details[1]), "%s scan", appliedSettings.scan_internal ? "Internal" : "External");
    snprintf(details[2], sizeof(details[2]), "%u averages", appliedSettings.scan_avg);
  } else {
    if (policy.expect_ecg) snprintf(details[1], sizeof(details[1]), "ECG %.0f sps", ECG_samplingRate);
    if (policy.expect_bioz) snprintf(details[2], sizeof(details[2]), "BIOZ %.0f sps", BIOZ_samplingRate);
  }
  memcpy(details[3], lines[3], sizeof(details[3]));
  EcgPanel::publishDisplay(lines, details);
}

bool holdOff(gpio_num_t pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  return gpio_hold_en(pin) == ESP_OK;
}

void enterDeepSleep(const char* reason, bool lowBattery) {
  if (!lowBattery && digitalRead(BUTTON_PIN) == HIGH) return;
  LOGI("%s, preparing deep sleep", reason);
  sleepFaults = 0;
  const bool workerWasRunning = EcgPanel::workerRunning();
  const bool workerStopped = EcgPanel::stopI2cTask();
  if (!workerStopped) sleepFaults |= 1U << 3;
  if (!workerStopped && !lowBattery) {
    EcgPanel::cancelWorkerStop();
    LOGE("Sleep canceled: I2C worker did not stop");
    return;
  }
  if (lowBattery && workerStopped) {
    const auto recheck = EcgPanel::readBatteryForPowerCheck();
    const bool measured = recheck.valid;
    const float threshold = lowBatteryWakeLock ? BATTERY_RESTART_VOLT : BATTERY_SHUTDOWN_VOLT;
    if (externalPower(recheck, millis()) || (measured && recheck.voltage > threshold) ||
        (!measured && !lowBatteryWakeLock)) {
      if (workerWasRunning) EcgPanel::startI2cTask();
      return;
    }
  }

  const bool wasRunning = measurement_running;
  if (measurement_running) stopMeasurement();
  serialOutFlush(200);
  bleStop();
  if (bleShutdownIncomplete) sleepFaults |= 1U << 4;
  if (afeInitialized) {
    afe.end();
    afe.swReset();
    afe.readAllRegisters();
    sleepGenReadback = cnfg_gen.all & 0xffffff;
    const uint32_t interrupt1 = en_int1.all;
    const uint32_t interrupt2 = en_int2.all;
    max30001_cnfg_gen_reg_t power{};
    power.all = sleepGenReadback;
    if (sleepGenReadback == 0xffffff || power.bit.en_ecg || power.bit.en_bioz || power.bit.en_ulp_lon ||
        (interrupt1 & 0xffff00) || (interrupt2 & 0xffff00)) sleepFaults |= 1U;
  } else sleepGenReadback = 0;
  if (workerStopped) sleepFaults |= EcgPanel::shutDownBus();

  // A new press during shutdown belongs to the active session. Restore the
  // buses and devices before resuming it.
  const auto battery = EcgPanel::panelSnapshot().battery;
  const bool powerRestored = lowBattery && externalPower(battery, millis());
  if (powerRestored || (!lowBattery && digitalRead(BUTTON_PIN) == HIGH)) {
    EcgPanel::reopenBus(settings.i2cClock);
    if (workerWasRunning) EcgPanel::startI2cTask();
    if (afeInitialized) {
      afe.begin();
      installAfeCounters();
      applyConfiguration(appliedSettings, wasRunning);
    }
    if (ble_en && !bleShutdownIncomplete) bleStart();
    ignoreWakeRelease = digitalRead(BUTTON_PIN) == HIGH;
    LOGW("Sleep canceled: %s", powerRestored ? "external power returned" : "wake button pressed");
    return;
  }

  lowBatteryWakeLock = lowBattery;
  sleepReportTag = 0x45434732;
  detachInterrupt(digitalPinToInterrupt(BUTTON_PIN));
  digitalWrite(LED_PIN, LOW);
#ifdef NEOPIXEL_POWER
  if (!holdOff(static_cast<gpio_num_t>(NEOPIXEL_POWER))) sleepFaults |= 1U << 5;
#endif
#ifdef PIN_I2C_POWER
  if (workerStopped && !holdOff(static_cast<gpio_num_t>(PIN_I2C_POWER))) sleepFaults |= 1U << 5;
#endif
  gpio_deep_sleep_hold_en();
  const bool wakeHeld = digitalRead(BUTTON_PIN) == HIGH;
  rtc_gpio_init(BUTTON_PIN_GPIO);
  rtc_gpio_set_direction(BUTTON_PIN_GPIO, RTC_GPIO_MODE_INPUT_ONLY);
  rtc_gpio_pullup_dis(BUTTON_PIN_GPIO);
  rtc_gpio_pulldown_en(BUTTON_PIN_GPIO);
  if (wakeHeld || esp_sleep_enable_ext0_wakeup(BUTTON_PIN_GPIO, 1) != ESP_OK) {
    sleepFaults |= 1U << 6;
    esp_sleep_enable_timer_wakeup(1000000ULL);
  }
  esp_deep_sleep_start();
}

void serviceBatteryShutdown(uint32_t now) {
  static uint32_t lastSample = 0;
  static uint32_t lowSince = 0;
  static bool confirming = false;
  static bool warning = false;
  const auto sample = EcgPanel::panelSnapshot().battery;
  const bool fresh = EcgPanel::freshBattery(sample, now) && sample.voltage >= 2.5f;
  const bool low = fresh && sample.percent < BATTERY_LOW_PERCENT;
  if (low && !warning) LOGW("Low battery %.0f %%", sample.percent);
  warning = low;
  if (!fresh || externalPower(sample, now) || sample.voltage > BATTERY_SHUTDOWN_VOLT) {
    confirming = false;
    return;
  }
  if (sample.at == lastSample) return;
  if (!confirming || sample.at - lastSample > EcgPanel::kBatteryFreshMs) {
    lowSince = sample.at;
    confirming = true;
  }
  lastSample = sample.at;
  if (sample.at - lowSince >= BATTERY_SHUTDOWN_HOLD_MS) enterDeepSleep("Low battery", true);
}

/******************************************************************************************************/
// Setup
/******************************************************************************************************/

void setup() {

  #if defined(ARDUINO_ARCH_ESP32)
    // Release any previous deep-sleep holds so we can drive pins normally
    gpio_deep_sleep_hold_dis();
    gpio_hold_dis((gpio_num_t)LED_PIN);
    rtc_gpio_deinit(BUTTON_PIN_GPIO);
#ifdef NEOPIXEL_POWER
    gpio_hold_dis(static_cast<gpio_num_t>(NEOPIXEL_POWER));
#endif
#ifdef PIN_I2C_POWER
    gpio_hold_dis(static_cast<gpio_num_t>(PIN_I2C_POWER));
#endif
  #endif

  currentLogLevel = LOG_LEVEL;

  // Serial Setup
  Settings saved;
  const ProfileState bootProfile = readProfile(saved);
  if (bootProfile == ProfileState::Legacy || bootProfile == ProfileState::Current) settings = saved;
  Serial.begin(settings.hostBaud);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#if ARDUINO_USB_MODE == 0
  USB.onEvent(ARDUINO_USB_STARTED_EVENT, [](void*, esp_event_base_t, int32_t, void*) {
    ++usbMountGeneration;
  });
#endif
#endif
  applyLinkSettings();
  logSetOutput(usbDiagnostics);

  printWakeupReason();

  // Initialize LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(BUTTON_PIN, INPUT_PULLDOWN);
  button_raw_state = digitalRead(BUTTON_PIN);
  button_state = button_raw_state;
  last_button_change_us = micros();
  ignoreWakeRelease = button_state == HIGH;
  if constexpr (kVbusPin >= 0) pinMode(kVbusPin, INPUT);
#ifdef PIN_I2C_POWER
  pinMode(PIN_I2C_POWER, OUTPUT);
  digitalWrite(PIN_I2C_POWER, HIGH);
#endif
  delay(10);
  applyPanelSettings();
  EcgPanel::startI2cController(settings.i2cClock);
  const auto initial = EcgPanel::readBatteryForPowerCheck();
  const bool initialBattery = initial.valid;
  if (!externalPower(initial, millis()) &&
      ((lowBatteryWakeLock && (!initialBattery || initial.voltage < BATTERY_RESTART_VOLT)) ||
       (initialBattery && initial.voltage >= 2.5f && initial.voltage <= BATTERY_SHUTDOWN_VOLT))) {
    lowBatteryWakeLock = true;
    enterDeepSleep("Low battery at boot", true);
  }
  lowBatteryWakeLock = false;

  // Initialize PSRAM (optional check)
  #ifdef ARDUINO_ARCH_ESP32
    if (psramInit()) {
      LOG("PSRAM: total=");
      LOG("%lu", static_cast<unsigned long>(ESP.getPsramSize()));
      LOG(" free=");
      LOGln("%lu", static_cast<unsigned long>(ESP.getFreePsram()));
    } else {
      LOGln("No PSRAM available.");
    }
  #endif

  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), handleButtonPress, CHANGE);

  // AFE Initialization
  afe.begin();
  afeInitialized = true;
  installAfeCounters();
  LOGI("MAX30001G initialized");

  // Read device info
  afe.readInfo();
  afe.printInfo();

  // Health check
  LOGI("Running health check...");
  HealthCheckResult result = afe.healthCheck();
  const bool info_ok = (result.info_reg != 0U);
  const bool status_ok = !result.fault_present;
  if (result.spi_ok && info_ok && status_ok) {
    LOGI("Health check: PASS");
  } else {
    LOGE("Health check: FAIL");
  }

  afeAvailable = result.spi_ok;
  if (ble_en) {
    bleStart();
    if (!ble_on && !bleShutdownIncomplete) {
      ble_mode = BLE_MODE_DEFAULT;
      ble_pwr = BLE_PWR_AUTO;
      strlcpy(ble_name, Settings{}.ble_name, sizeof(ble_name));
      bleStart();
    }
  }
  if (!applyConfiguration(settings, settings.autostart)) {
    const Settings bootSettings = settings;
    Settings defaults;
    defaults.ble_en = bootSettings.ble_en;
    defaults.ble_mode = bootSettings.ble_mode;
    defaults.ble_pwr = bootSettings.ble_pwr;
    strlcpy(defaults.ble_name, bootSettings.ble_name, sizeof(defaults.ble_name));
    defaults.usbDecimation = bootSettings.usbDecimation;
    defaults.bleDecimation = bootSettings.bleDecimation;
    defaults.usbThroughput = bootSettings.usbThroughput;
    defaults.bleThroughput = bootSettings.bleThroughput;
    defaults.hostBaud = bootSettings.hostBaud;
    defaults.i2cClock = bootSettings.i2cClock;
    defaults.oledContrast = bootSettings.oledContrast;
    applyConfiguration(defaults, false);
    lastAfeRecovery = "boot AFE defaults (Off)";
  }
  snprintf(bootReport, sizeof(bootReport),
           "MAX30001G %s, %s; wake reason %d; %s profile; initial SPI %s, AFE %s, OLED %s, gauge %s, BLE %s",
           FIRMWARE_VERSION, ARDUINO_BOARD, static_cast<int>(esp_sleep_get_wakeup_cause()),
           bootProfile == ProfileState::Current ? "saved" : bootProfile == ProfileState::Legacy ? "legacy" :
           bootProfile == ProfileState::Invalid ? "invalid (defaults)" : "factory",
           result.spi_ok ? "ready" : "failed", afeAvailable ? "ready" : "unavailable",
           "worker checking", EcgPanel::panelSnapshot().gaugeReady ? "ready" : "unavailable",
           ble_on ? "on" : "off");

  updatePanelModel();
  if (!EcgPanel::startI2cTask()) LOGE("I2C worker could not start");
  LOGI("Type ? for MAX30001G firmware %s help", FIRMWARE_VERSION);
}

void serviceAcquisition() {
  // Service the FIFO before accepting commands that can change its interpretation.
  if (measurement_running) {
    const uint32_t started = micros();
    if (lastAcquisitionUs) maxAcquisitionGapUs = max(maxAcquisitionGapUs, started - lastAcquisitionUs);
    lastAcquisitionUs = started;
    afe.update(current_mode == MODE_BIOZ_CAL);
    const uint32_t elapsed = micros() - started;
    maxAcquisitionUs = max(maxAcquisitionUs, elapsed);
    dataToSerialBuff();
    checkDataTimeouts();
  }
}

/******************************************************************************************************/
// Main Loop
/******************************************************************************************************/

void loop() {
  current_time = micros();
  ++loopPasses;
  static uint32_t lastWorkerRetry = 0;
  if (EcgPanel::workerNeedsRestart() && millis() - lastWorkerRetry >= 2000) {
    lastWorkerRetry = millis();
    if (!EcgPanel::startI2cTask()) LOGE("I2C worker could not start");
  }
  static uint32_t rateStart = 0;
  const uint32_t rateNow = millis();
  if (rateNow - rateStart >= 5000) {
    rateWindowMs = rateNow - rateStart;
#ifdef ECG_CPU_RUNTIME_STATS
    static configRUN_TIME_COUNTER_TYPE previousIdle[configNUMBER_OF_CORES]{};
    static int64_t previousTime = 0;
    const int64_t nowUs = esp_timer_get_time();
    const int64_t elapsedUs = nowUs - previousTime;
    for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
      const auto idle = ulTaskGetIdleRunTimeCounterForCore(core);
      const auto delta = idle - previousIdle[core];
      cpuBusy[core] = 100.0f * (1.0f - min(1.0f, static_cast<float>(delta) / elapsedUs));
      previousIdle[core] = idle;
    }
    cpuWindowReady = previousTime != 0;
    previousTime = nowUs;
#endif
    observedEcgRate = (ecgSamples - lastEcgTotal) * 1000.0f / rateWindowMs;
    observedBiozRate = (biozSamples - lastBiozTotal) * 1000.0f / rateWindowMs;
    loopRate = (loopPasses - lastLoopTotal) * 1000.0f / rateWindowMs;
    lastEcgTotal = ecgSamples;
    lastBiozTotal = biozSamples;
    lastLoopTotal = loopPasses;
    rateStart = rateNow;
  }

  // Button Update
  // =======================================================
  if (button_edge_pending) {
    noInterrupts();
    button_edge_pending = false;
    interrupts();

    const int reading = digitalRead(BUTTON_PIN);
    if (reading != button_raw_state) {
      button_raw_state = reading;
      last_button_change_us = current_time;
    }
  }

  if ((button_raw_state != button_state) &&
      ((current_time - last_button_change_us) >= BUTTON_DEBOUNCE_US)) {
    button_state = button_raw_state;

    if (button_state == HIGH) {
      button_pressed_us = current_time;
      digitalWrite(LED_PIN, HIGH);
      led_state = true;
    } else {
      const uint32_t press_duration_us = current_time - button_pressed_us;
      digitalWrite(LED_PIN, LOW);
      led_state = false;

      if (ignoreWakeRelease) {
        ignoreWakeRelease = false;
      } else if (press_duration_us >= BUTTON_LONG_PRESS_US) {
        enterDeepSleep("Long press", false);
      } else {
        EcgPanel::nextPage();
      }
    }
  }

  serviceAcquisition();

  serialOutUpdate();
  if (lifecycleAction == LifecycleAction::None) {
    if (bleReady()) serviceCommands(ble, ble_lr, ble_input_buff, CommandSource::Ble, bleOutput);
    if (lifecycleAction == LifecycleAction::None && usbSessionSeen && Serial) {
      serviceCommands(Serial, serial_lr, serial_input_buff, CommandSource::UsbSerial, usbOutput);
    }
  }
  serviceLifecycle();
  const uint32_t now_ms = millis();
  if (lifecycleAction == LifecycleAction::None) serviceBleWatchdog(now_ms);

  // Battery: low warning and shutdown
  serviceBatteryShutdown(now_ms);
  updatePanelModel();

  // Blink LED
  // =========
  if (button_state == LOW) {
    const uint32_t interval_us = led_state ? BLINK_INTERVAL_ON_US : BLINK_INTERVAL_OFF_US;
    if ((current_time - last_blink_us) >= interval_us) {
      led_state = !led_state;
      digitalWrite(LED_PIN, led_state ? HIGH : LOW);
      last_blink_us = current_time;
    }
  }

  // Small delay, to maintain loop timing and prevent overwhelming the system
  // ===========
  const uint32_t elapsed_us = micros() - current_time;
  if (!measurement_running && !Serial.available() && (!ble_on || !ble.available())) {
    vTaskDelay(1);
  } else if (elapsed_us < LOOP_INTERVAL_US) {
    delayMicroseconds(static_cast<unsigned int>(LOOP_INTERVAL_US - elapsed_us));
  }
}
