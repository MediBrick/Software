/**
 * For the MediBrick 3 Channel Thermistor Board
 * @author Urs Utzinger
 * @copyright MIT 
 * Supported boards (selected automatically from the board you compile for):
 *   - ESP32 (SparkFun Thing Plus C, WROOM): ADC up to 2 MHz, 3 thermistors
 *   - ESP32-S3 (Adafruit Feather ESP32-S3):  ADC up to 83 kHz, 2 thermistors, 3 if I2C is turned off
 *   - ESP32-C5 (SparkFun Thing Plus): ADC up to 83 kHz, 3 thermistors with I2C on or off
 *
 * OpenAI Codex and Anthropic Claude assisted development
 **/

/* ============================================================================================================================ */
// Includes and library imports
/* ============================================================================================================================ */

#include "Arduino.h"
#include <algorithm>
#include <atomic>
#include <float.h>
#include <Preferences.h>
#include <RingBuffer.h>
#include <BLESerial.h>
#include "DriverDiagnostics.h"
#include "TemperatureAdc.h"
#define LOG_LEVEL LOG_LEVEL_INFO
#include <Linereader.h>
#include <Wire.h>
#include <SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "driver/rtc_io.h"
#include "esp_heap_caps.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/idf_additions.h"
#include "soc/soc_caps.h"

/* ============================================================================================================================ */
// Constants and types
/* ============================================================================================================================ */

#define BAUDRATE 500000                        // baud rate of the USB serial port (ignored by native USB)
#define BLE_NAME "MediBrickThermistor"         // default BLE device name
constexpr size_t BLE_NAME_LIMIT = 21;
constexpr size_t BLE_PROFILE_NAME_BYTES = 25;  // preserve the saved profile layout and read older names

#define BLE_MODE_DEFAULT 0                     // 0 Fast, 1 LowPower, 2 LongRange, 3 Balanced (same order as the library's Mode enum)
#define BLE_PWR_AUTO 127                       // BLE transmit power: the default of the BLE mode
#define BLE_PWR_MIN (-24)                      // dBm
#define BLE_PWR_MAX 9                          // dBm
#define BLE_STALL_MS 5000                      // BLE output buffer half full and nothing sent for this long: the BLE sender is stuck
#define BATTERY_LOW_PERCENT 10.0f              // low battery warning below this level
constexpr float BATTERY_SHUTDOWN_VOLT = 3.30f;
constexpr float BATTERY_RESTART_VOLT = 3.50f;
constexpr uint32_t BATTERY_SHUTDOWN_HOLD_US = 5000000;
constexpr uint32_t GAUGE_SETTLE_US = 1100000;
// Stock boards have no GPIO wired to VBUS. Use an unassigned input only with
// an active-high 3.3 V USB power detector fitted to the assembly.
constexpr int USB_POWER_SENSE_PIN = -1;

// Data outputs, bit mask in the settings
#define DATA_OUT_USB  0x01                     // send data over USB serial
#define DATA_OUT_BLE  0x02                     // send data over BLE serial
#define DATA_OUT_ALL  (DATA_OUT_USB | DATA_OUT_BLE)  // both

#define OUT_BUFFER_SIZE 8192                   // bytes per output link (power of 2), holds the lines of several ADC reads
#define OUT_CHUNK_BYTES  128                   // bytes moved from an output buffer to a link in one step
constexpr uint32_t BLE_BATCH_MAX_WAIT_US = 80000;
constexpr size_t BLE_BATCH_BYTES = 105;
constexpr uint32_t BLE_BATCH_MIN_ROWS_PER_SEC = 20;
constexpr uint32_t ADC_WAIT_TICK_US = (1000000UL + configTICK_RATE_HZ - 1) / configTICK_RATE_HZ;
constexpr uint32_t ADC_WAIT_MAX_TICK_US = 1000;
constexpr uint32_t ADC_WAIT_MIN_FRAME_TICKS = 4;
constexpr bool ADC_WAIT_DEFAULT_ENABLED = true;
constexpr size_t REPLY_BYTES = 5632;            // reserve enough for a complete help reply
constexpr size_t COMMAND_BYTES_PER_PASS = 128;
constexpr uint32_t COMMAND_DRAIN_MS = 1000;
constexpr uint32_t BLE_PEER_CLOSE_RETRY_MS = 250;
constexpr uint32_t BLE_ACTION_CLOSE_MS = 1500;
constexpr uint32_t SLEEP_NOTICE_MS = 800;
constexpr char REPLY_PREFIX[] = "[#] ";
constexpr int REPLY_QUERY = -1;
static_assert(REPLY_BYTES < OUT_BUFFER_SIZE, "Leave room for telemetry and diagnostics");

// Highest ADC attenuation (11 dB or 12 dB depending on ESP32 core version)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define M_ADC_ATTENUATION ADC_ATTEN_DB_12
#else
  #define M_ADC_ATTENUATION ADC_ATTEN_DB_11
#endif
#define M_LINE_CHARS_PER_VALUE 8               // ", -1234" or ", 25.3", used to estimate the serial load

// Output modes
#define MODE_STOP         0                    // stop acquisition, keep the selected output mode
#define MODE_RESISTANCE   1                    // thermistor resistance in Ohm
#define MODE_TEMPERATURE  2                    // temperature in degrees Celsius
#define MODE_VOLTAGE      3                    // voltage difference of the bridge in mV
#define MODE_HALF_BRIDGE  4                    // voltage of each ADC input in mV
constexpr char FIRMWARE_VERSION[] = "2.0.0-dev";
constexpr uint32_t SERIAL_TRIGGER_TIMEOUT_MS = 0; // optional bench pause

// Button (to GND, internal pull-up): short press switches the display screen, long press goes to deep sleep, a press wakes up.
// The pin must be an RTC GPIO to wake from deep sleep, and is not used by the thermistors, I2C or a strapping pin.
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  #define BUTTON_PIN 12                        // Feather ESP32-S3: D12
#elif defined(CONFIG_IDF_TARGET_ESP32C5)
  #define BUTTON_PIN 0                         // Thing Plus ESP32-C5: GPIO0, ALRT jumper open
#else
  #define BUTTON_PIN 27                        // Thing Plus C: A10 / pin 27
#endif
#define BUTTON_DEBOUNCE_US    50000UL
#define BUTTON_LONG_PRESS_US  2000000UL

#if defined(ARDUINO_ESP32C5_THING_PLUS)
constexpr gpio_num_t PERIPHERAL_POWER_PIN = GPIO_NUM_26; // 3.3V_P regulator enable when LP is jumpered
#endif

// Battery gauge (MAX17048) and OLED (SSD1306) on the I2C bus, only used while I2C is on (w1)
#define BATTERY_UPDATE_INTERVAL_US       2000000UL
#define DISPLAY_BATTERY_UPDATE_INTERVAL_US 1000000UL
#define DISPLAY_DATA_UPDATE_INTERVAL_US   500000UL
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT   32
#define SCREEN_ADDRESS 0x3C
constexpr uint16_t PANEL_I2C_TIMEOUT_MS = 5;
constexpr uint32_t PANEL_RETRY_US = 5000000;
constexpr uint32_t BATTERY_STALE_US = 3 * BATTERY_UPDATE_INTERVAL_US;
constexpr uint32_t PANEL_I2C_STANDARD_HZ = 100000;
constexpr uint32_t PANEL_I2C_FAST_HZ = 400000;
constexpr uint8_t DEFAULT_OLED_CONTRAST = 0x8F; // Adafruit SSD1306 default for the 128x32 panel.
constexpr size_t OLED_CHUNK_BYTES = 24;  // Fits a 32-byte Wire buffer with its control byte.
constexpr size_t OLED_FRAME_BYTES = SCREEN_WIDTH * (SCREEN_HEIGHT / 8);
#define BAT_X 0
#define BAT_Y 16
#define BAT_W 64
#define BAT_H 16
#define BAT_FULL (BAT_W - 9)
#define BAT_THICK 10
#define CHRG_X 1
#define CHRG_Y 1

// Where a command came from, the answer goes back there
// (needs to be before the first function, the Arduino build generates function prototypes there)
enum class CommandSource : uint8_t { Usb, Ble };  // command received over USB serial or BLE serial

/* ============================================================================================================================ */
// System information (fixed properties of the microcontroller)
/* ============================================================================================================================ */

// Fixed properties of the microcontroller, selected by the board you compile for.
// The continuous ADC (AudioTools AnalogAudioStream) only supports ADC unit 1.
// One read from the ADC is one DMA frame, the driver limits a frame to 4092 bytes. 
// Each conversion result takes SOC_ADC_DIGI_RESULT_BYTES in the frame (ESP32: 2, ESP32-S3 and ESP32-C5: 4).
// The total sampling rate (all ADC channels together) is limited by the chip.
// ADC channel numbers are NOT the same as pins, they depend on the chip, see Thermistor_Brick/assembly.md.
// Each thermistor needs two ADC channels (A and B side of the Wheatstone bridge), the board reports the voltage difference B-A.
struct SystemInfo {
  const char*  name;                   // board name
  uint8_t      adc_result_bytes;       // bytes per conversion result inside a DMA frame
  uint8_t      adc_bit_width;          // bits per conversion
  uint32_t     max_frame_bytes;        // largest DMA frame (one read)
  uint32_t     max_frame_samples;      // max_frame_bytes / adc_result_bytes
  uint32_t     min_adc_rate;           // Hz, total over all ADC channels
  uint32_t     max_adc_rate;           // Hz, total over all ADC channels
  uint8_t      max_adc_channels;       // 2 per thermistor
  uint8_t      max_adc_channels_i2c;   // ADC channels available while I2C is on (pins shared with SDA/SCL otherwise)
  uint8_t      default_adc_channels;   // ADC channels used when nothing is saved
  bool         usb_native;             // true: native USB (baud rate is ignored), false: USB-UART bridge (baud rate is the real line rate)
  uint32_t     usb_default_bps;        // conservative default for the sustainable USB payload in bytes/s while running the application
  uint32_t     ble_default_bps;        // conservative default for the sustainable BLE payload in bytes/s while running the application
  adc_channel_t adc_map[6];            // ADC channel of: Thermistor 1 A, 1 B, 2 A, 2 B, 3 A, 3 B
};

// Link throughput defaults (bytes/s of text payload)
// Measured with SerialUI test programs on an ESP32-S3 that did little else than streaming:
//   native USB: ~870 kBytes/s, BLE: ~129 kBytes/s
// The temperature application also runs the ADC and formats text, the BLE rate depends strongly on the central
// (phones/OS negotiate shorter MTU and longer connection intervals), therefore about 1/4 of the measurement is used.
//   ESP32-S3 USB:  native USB CDC, baud rate is ignored, 870 -> 200 kBytes/s
//   ESP32 USB:     USB-UART bridge (CP2102N on the Thing Plus C), the baud rate is the real line rate,
//                  10 bits per byte, 80% usable. Raise BAUDRATE to increase this.
//   BLE:           ESP32-S3 129 -> 30 kBytes/s. For the ESP32 no measurement exists, it has the same radio and
//                  a slower CPU, so use slightly less: 25 kBytes/s.
// Both defaults can be changed at runtime and saved with the Lsu and Lbu commands.
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  // Adafruit Feather ESP32-S3: only 5 ADC1 pins are free (D5, D6, A5/GPIO8, D9, D10),
  // GPIO3 and GPIO4 are ADC1 too but are used by I2C (STEMMA QT).
  // Therefore two thermistors are available, a third one needs I2C to be turned off:
  // wire it to ADC1_CH7 (A5) and ADC1_CH3 (GPIO4, SCL).
  static const SystemInfo SYS = {    // properties of this board
    "ESP32-S3", SOC_ADC_DIGI_RESULT_BYTES, 12, TemperatureAdc::MAX_FRAME_BYTES, TemperatureAdc::MAX_FRAME_BYTES / SOC_ADC_DIGI_RESULT_BYTES,
    SOC_ADC_SAMPLE_FREQ_THRES_LOW, SOC_ADC_SAMPLE_FREQ_THRES_HIGH,
    6, 4, 4,
    true, 200000, 30000,
    { ADC_CHANNEL_8,   // GPIO9  (D9)   Thermistor 1 A
      ADC_CHANNEL_9,   // GPIO10 (D10)  Thermistor 1 B
      ADC_CHANNEL_4,   // GPIO5  (D5)   Thermistor 2 A
      ADC_CHANNEL_5,   // GPIO6  (D6)   Thermistor 2 B
      ADC_CHANNEL_7,   // GPIO8  (A5)   Thermistor 3 A
      ADC_CHANNEL_3 }  // GPIO4  (SCL)  Thermistor 3 B
  };
#elif defined(CONFIG_IDF_TARGET_ESP32C5)
  // The SparkFun C5 uses GPIO23/24 for Qwiic, leaving all six ADC1 pins available.
  static const SystemInfo SYS = {
    "ESP32-C5", SOC_ADC_DIGI_RESULT_BYTES, 12, TemperatureAdc::MAX_FRAME_BYTES, TemperatureAdc::MAX_FRAME_BYTES / SOC_ADC_DIGI_RESULT_BYTES,
    SOC_ADC_SAMPLE_FREQ_THRES_LOW, SOC_ADC_SAMPLE_FREQ_THRES_HIGH,
    6, 6, 6,
    true, 40000, 25000,               // conservative USB Serial/JTAG and BLE limits, pending measurements
    { ADC_CHANNEL_5,   // A5 / GPIO6  Thermistor 1 A
      ADC_CHANNEL_4,   // A4 / GPIO5  Thermistor 1 B
      ADC_CHANNEL_3,   // A3 / GPIO4  Thermistor 2 A
      ADC_CHANNEL_2,   // A2 / GPIO3  Thermistor 2 B
      ADC_CHANNEL_1,   // A1 / GPIO2  Thermistor 3 A
      ADC_CHANNEL_0 }  // A0 / GPIO1  Thermistor 3 B
  };
#elif defined(CONFIG_IDF_TARGET_ESP32)
  // Sparkfun ESP32 Thing Plus C (ESP32 WROOM)
  static const SystemInfo SYS = {    // properties of this board
    "ESP32", SOC_ADC_DIGI_RESULT_BYTES, 12, TemperatureAdc::MAX_FRAME_BYTES, TemperatureAdc::MAX_FRAME_BYTES / SOC_ADC_DIGI_RESULT_BYTES,
    SOC_ADC_SAMPLE_FREQ_THRES_LOW, SOC_ADC_SAMPLE_FREQ_THRES_HIGH,
    6, 6, 6,
    false, (BAUDRATE / 10) * 8 / 10, 25000,
    { ADC_CHANNEL_5,   //    33         Thermistor 1 A
      ADC_CHANNEL_4,   //    32         Thermistor 1 B
      ADC_CHANNEL_6,   // A2 34         Thermistor 2 A
      ADC_CHANNEL_3,   // A3 39         Thermistor 2 B
      ADC_CHANNEL_0,   // A4 36         Thermistor 3 A
      ADC_CHANNEL_7 }  // A5 35         Thermistor 3 B
  };
#else
  #error "Select an ESP32, ESP32-S3 or ESP32-C5 board supported by Temperature Firmware."
#endif

/* ============================================================================================================================ */
// Settings: factory defaults and storage layout
// Everything here can be changed over the serial port and stored in non volatile memory (see helpMenu()).
// The DEFAULT_ values are the factory defaults, used when nothing has been saved.
/* ============================================================================================================================ */

#define DEFAULT_MODE        MODE_TEMPERATURE   // output temperature
#define DEFAULT_I2C         true               // I2C bus in use
#define DEFAULT_BIN_SIZE    168                // ADC samples averaged per output sample
#define DEFAULT_OUT_RATE    50                 // output samples per thermistor per second
// Body temperature, thermistor 4.5k to 7k: thermistor arm node = 3.32V * Rt/(Rt+20k) = 0.61V to 0.86V,
// reference node = 3.32V * 10k/(10k+20k) = 1.11V. All of it fits the accurate range of 1 (100..1250mV).
#define DEFAULT_ATTEN       1                  // index into ATTEN_TABLE: 2.5 dB
#define DEFAULT_DATA_OUT    DATA_OUT_USB       // data goes to USB only
#define DEFAULT_LOG_LEVEL   LOG_LEVEL_INFO     // log level

// Nominal values, measure V_IN and the bridge resistors on your board and enter them with the v and r commands
#define DEFAULT_V_IN        3320               // bridge supply voltage in mV

// Bridge resistors per thermistor {R1, R2, R3} in command order, see README section "Bridge resistors":
// R1 = PCB R2/R6/R9 (20k), R2 = PCB R1/R5/R8 (10k), R3 = PCB R3/R4/R7 (20k, in series with the thermistor)
// Version 1 of the board with all 10k resistors (values measured before it was assembled):
//static const int32_t DEFAULT_R[3][3] = {       // in Ohm
//  {  9960, 9970,  9960 },   // Thermistor 1  (R3 alternative 9940)
//  {  9950, 9990,  9970 },   // Thermistor 2  (R3 alternative 9900)
//  { 10000, 9980, 10030 },   // Thermistor 3  (R3 alternative 10000)
//};
// Current version with 20k and 10k resistors (nominal values):
static const int32_t DEFAULT_R[3][3] = {       // in Ohm
  { 20000, 10000, 20000 },  // Thermistor 1
  { 20000, 10000, 20000 },  // Thermistor 2
  { 20000, 10000, 20000 },  // Thermistor 3
};

// From thermistor manufacturer datasheet
// See  [Steinhart-Hart inverse fit.ods](https://github.com/MediBrick/Thermistor_Brick/tree/main)
#define DEFAULT_A_COEFF 0.001111285538f        // Steinhart-Hart coefficient A
#define DEFAULT_B_COEFF 0.0002371215953f       // Steinhart-Hart coefficient B
#define DEFAULT_C_COEFF 0.00000007520676806f   // Steinhart-Hart coefficient C

constexpr char LEGACY_NAMESPACE[] = "thermistor";
constexpr char PROFILE_NAMESPACE[] = "thermistor-v3";
constexpr char PROFILE_KEY[] = "profile";
constexpr uint32_t PROFILE_VERSION = 7;
constexpr uint8_t DEFAULT_DECIMATION = 1;
constexpr int32_t MAX_BRIDGE_RESISTOR = 10000000; // keeps the bridge calculation within int64_t

// | attenuation     | range   | accurate range |
// | ------------    | --------| -------------- |
// | ADC_ATTEN_DB_0  | 0..1.1V | 100-950mV      |
// | ADC_ATTEN_DB_2_5| 0..1.5V | 100-1250mV     |
// | ADC_ATTEN_DB_6  | 0..2.2V | 150-1750mV     |
// | ADC_ATTEN_DB_12 | 0..3.9V | 150-2450mV     | * depends on resistors

struct Settings {                // all settings that can be changed by the user
  uint8_t  mode;             // selected reporting mode, MODE_RESISTANCE through MODE_HALF_BRIDGE
  uint8_t  autostart;        // 0: wait for start, 1: start acquisition at boot
  uint8_t  channels;         // ADC channels: 2, 4 or 6 (= 1, 2 or 3 thermistors)
  uint8_t  legacy_half_bridge; // schemas 3–6 stored the bridge flag here. Reserved as zero in schema 7.
  uint8_t  i2c;              // 1: I2C bus in use, with its pins unavailable as ADC inputs
  uint16_t out_rate;         // output samples per thermistor per second
  uint16_t bin_size;         // ADC samples averaged per output sample
  uint32_t usb_bps;          // estimated sustainable USB payload in bytes/s
  uint32_t ble_bps;          // estimated sustainable BLE payload in bytes/s
  uint8_t  data_out;         // selected USB and/or BLE telemetry links
  uint8_t  log_level;        // LOG_LEVEL_DEBUG .. LOG_LEVEL_NONE
  char     ble_name[BLE_PROFILE_NAME_BYTES]; // BLE device name, applied when BLE starts
  uint8_t  ble_en;           // 1: BLE started at boot
  uint8_t  ble_mode;         // BLE mode: 0 Fast, 1 LowPower, 2 LongRange, 3 Balanced
  int8_t   ble_pwr;          // BLE transmit power in dBm (advertising, scanning and connection), BLE_PWR_AUTO = default of the mode
  uint32_t serial_baud;      // baud rate of the USB serial port, applied at boot (ignored by native USB)
  uint8_t  atten;            // index into ATTEN_TABLE
  int32_t  v_in;             // bridge supply in mV
  int32_t  r[3][3];          // bridge resistors per thermistor
  float    sh[3];            // Steinhart-Hart A, B, C
  uint8_t  usb_decimation;   // retain the schema-4 shared factor at this offset
  uint8_t  ble_decimation;
  uint8_t  oled_contrast;
  uint8_t  i2c_fast;         // 0: 100 kHz, 1: 400 kHz
};

struct BleRadioConfig {
  char name[BLE_PROFILE_NAME_BYTES];
  uint8_t mode;
  int8_t power;
};

enum class ProfileSource { Defaults, Legacy, Saved, Invalid };
struct SavedProfile {
  uint32_t version;
  Settings settings;
};
// Schema 3 ended at the coefficients. Schemas 4 and 5 added decimation and tail padding.
constexpr size_t PROFILE_V3_BYTES = offsetof(SavedProfile, settings) + offsetof(Settings, usb_decimation);
constexpr size_t PROFILE_V4_V5_BYTES = PROFILE_V3_BYTES + alignof(SavedProfile);
static_assert(PROFILE_V3_BYTES % alignof(SavedProfile) == 0 &&
              sizeof(SavedProfile) == PROFILE_V4_V5_BYTES, "Preserve the schema-3/4/5 binary layout");

struct BootReport {
  ProfileSource profile;
  esp_sleep_wakeup_cause_t wake_reason;
  bool autostart;
  bool adc_started;
  bool ble_requested;
  bool ble_started;
  bool gauge_found;
  bool display_found;
};

struct AttenEntry { uint8_t value; const char* range; };   // ADC attenuation setting and the input range it gives
static const AttenEntry ATTEN_TABLE[4] = {                 // selectable attenuations, index is the g command
#if defined(CONFIG_IDF_TARGET_ESP32C5)
  { ADC_ATTEN_DB_0,   "0..1.0V" },
  { ADC_ATTEN_DB_2_5, "0..1.3V" },
  { ADC_ATTEN_DB_6,   "0..1.9V" },
  { M_ADC_ATTENUATION, "0..3.3V" },
#else
  { ADC_ATTEN_DB_0,   "0..1.1V"  },
  { ADC_ATTEN_DB_2_5, "0..1.5V"  },
  { ADC_ATTEN_DB_6,   "0..2.2V"  },
  { M_ADC_ATTENUATION, "0..3.9V" },   // 11/12 dB depending on the ESP32 core version
#endif
};

/* ============================================================================================================================ */
// Global variables and objects
/* ============================================================================================================================ */

// State
Settings settings;                          // current settings
bool     measurement_running = false;       // ADC running
bool     data_reporting = false;            // telemetry is enabled separately from acquisition
bool     adc_wait_enabled = ADC_WAIT_DEFAULT_ENABLED; // live override, see Lq
uint64_t adc_wait_count = 0;                 // scheduling delays requested since boot
BootReport boot_report{};
const char* last_failure = nullptr;
const char* last_profile_result = nullptr;

DriverDiagnostics i2c_driver, gauge_driver, oled_driver;

// Battery, display and button
SFE_MAX1704X lipo(MAX1704X_MAX17048);       // battery gauge
class PanelDisplay : public Adafruit_SSD1306 {
public:
  using Adafruit_SSD1306::Adafruit_SSD1306;
  bool allocateFrame() {
    if (!buffer) buffer = static_cast<uint8_t*>(malloc(OLED_FRAME_BYTES));
    return buffer != nullptr;
  }
};
PanelDisplay display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire);
bool     i2c_started = false;               // Wire is running (I2C on)
bool     battery_available = false;
bool     display_available = false;
enum class GaugeStartup : uint8_t { Probe, ReadConfig, ClearSleep, ClearEnSleep, VerifyAwake, DisableHibernate };
GaugeStartup gauge_startup = GaugeStartup::Probe;
uint16_t gauge_awake_config = 0;
bool gauge_needs_mode_clear = false;
bool oled_needs_enable = false;
uint32_t last_gauge_attempt_us = 0;
uint32_t last_oled_attempt_us = 0;
int      applied_oled_contrast = -1;
int64_t  max_gauge_read_us = -1;            // -1 until the first periodic operation
int64_t  max_oled_transfer_us = -1;
int64_t  max_screen_render_us = -1;
float    cell_percent = NAN;
float    charge_rate_percent_per_hour = NAN;
float    cell_voltage = NAN;
enum DisplayMode { DISPLAY_STATUS, DISPLAY_BATTERY, DISPLAY_DATA };
DisplayMode display_mode = DISPLAY_BATTERY;
bool     display_update_requested = false;
uint8_t  oled_last_frame[OLED_FRAME_BYTES];
size_t   oled_offset = OLED_FRAME_BYTES;
bool     oled_frame_known = false;
uint8_t  battery_read_phase = 0;
uint16_t battery_raw[3] = {};
uint32_t battery_empty_since_us = 0;
bool     battery_empty_timing = false;
bool     battery_low_logged = false;
uint32_t last_display_us = 0;
uint32_t last_battery_us = 0;
uint32_t last_battery_sample_us = 0;
bool     battery_sample_current = false;
int16_t  last_bin_raw[6];                   // most recent converted ADC bin, before mode formatting
uint8_t  last_value_count = 0;
int      button_raw_state = HIGH;           // HIGH: released, LOW: pressed
int      button_state = HIGH;
bool     button_ignore_release = false;     // button was still held at boot (wake up), ignore that release
uint32_t last_button_change_us = 0;
uint32_t button_pressed_us = 0;

enum class BatterySampleState { Missing, Stale, Fresh };
BatterySampleState batterySampleState(uint32_t now_us) {
  if (!isfinite(cell_voltage)) return BatterySampleState::Missing;
  return battery_sample_current && now_us - last_battery_sample_us <= BATTERY_STALE_US ?
      BatterySampleState::Fresh : BatterySampleState::Stale;
}

const unsigned char BATTERY_BITMAP[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000
  0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,  // 00111111, 11111111, 11111111, 11111111, 01111111, 11111111, 11111111, 11110000
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00010000
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011000
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011000
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1E,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011110
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011010
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011010
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011010
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011010
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1E,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011110
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011000
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,  // 01000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00011000
  0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10,  // 01000000, 00000000, 00000000, 00010000, 00000000, 00000000, 00000000, 00010000
  0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,  // 00111111, 11111111, 11111111, 11111111, 11111111, 11111111, 11111111, 11110000
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00   // 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000, 00000000
};

char    out_text_buffer[64];                // one output line while it is formatted

// Command input
BLESerial       ble;                        // BLE serial interface
char            serial_input_buff[128];     // command received over USB serial
char            ble_input_buff[128];        // command received over BLE serial
LineReader<128> serial_lr;                  // collects USB serial characters to a command line
LineReader<128> ble_lr;                     // collects BLE serial characters to a command line

// Data output
using OutputQueue = RingBuffer<char, OUT_BUFFER_SIZE>;
OutputQueue usb_out_buff;
OutputQueue ble_out_buff;
uint32_t usb_lines_dropped = 0;             // lines lost because the USB buffer was full
uint32_t ble_lines_dropped = 0;             // lines lost because the BLE buffer was full
uint32_t formatted_lines_dropped = 0;
uint32_t replies_dropped = 0;
uint32_t ble_bytes_sent = 0;                // bytes written to the BLE link since boot
uint32_t ble_stall_disconnects = 0;         // Peer disconnects requested by the stall watchdog since boot
bool     ble_on = false;                    // BLE was started (settings.ble_en and begin() succeeded)
BleRadioConfig active_ble_config{};
std::atomic<uint32_t> ble_session_changes{0};
std::atomic<uint32_t> ble_peer_disconnects{0};
uint32_t handled_ble_session = 0;
uint32_t handled_ble_disconnects = 0;
bool ble_session_wrote = false;
bool ble_waiting_for_disconnect = false;
uint32_t ble_close_requested_ms = 0;
bool usb_telemetry_connected = false;
uint32_t ble_batch_started_us = 0;
size_t ble_reply_through = 0; // Queue position immediately after the last command reply.
uint8_t usb_rows_until_telemetry = 0;
uint8_t ble_rows_until_telemetry = 0;

enum class CommandAction { None, StopBle, RestartBle, ApplyProfile, Sleep, Reboot };
CommandAction pending_action = CommandAction::None;
CommandSource action_source = CommandSource::Usb;
uint32_t action_started_ms = 0;
bool action_closing_peer = false;
Settings pending_profile;
bool pending_profile_defaults = false;
bool pending_profile_name_shortened = false;
bool sleep_low_battery = false;
bool battery_startup_blocked = false;
RTC_DATA_ATTR bool low_battery_wake_lock = false;
bool shutdownPending();

void replyLine(Print& output, int level, const char* format, ...) {
  if (level != REPLY_QUERY && logGetLevel() > level) return;
  const char* label = level == REPLY_QUERY ? "#" : level == LOG_LEVEL_INFO ? "INFO" :
                      level == LOG_LEVEL_WARN ? "WARN" : "ERROR";
  va_list args;
  va_start(args, format);
  logVPrintLevellnTo(output, label, format, args);
  va_end(args);
}

// BLE statistics arrive in fragments. Prefix each complete line in the same
// staging buffer used for the logger-formatted command replies.
class CommandReply : public Stream {
public:
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}

  void clear() {
    used = 0;
    overflow = false;
    at_line_start = true;
  }

  size_t write(uint8_t byte) override { return write(&byte, 1); }
  size_t write(const uint8_t* data, size_t length) override {
    if (!prefix_lines) return append(data, length);
    for (size_t i = 0; i < length; ++i) {
      if (at_line_start && !append(reinterpret_cast<const uint8_t*>(REPLY_PREFIX), sizeof(REPLY_PREFIX) - 1)) return i;
      if (!append(data + i, 1)) return i;
      at_line_start = data[i] == '\n';
    }
    return length;
  }

  void printBleStats(BLESerial& serial) {
    prefix_lines = true;
    serial.printStats(*this);
    prefix_lines = false;
  }

  void enqueue(OutputQueue& queue) {
    if (overflow) {
      ++replies_dropped;
      clear();
      replyLine(*this, LOG_LEVEL_ERROR, "Command reply too long");
    }
    if (used && queue.push(buffer, used) != used) ++replies_dropped;
  }

private:
  size_t append(const uint8_t* data, size_t length) {
    if (overflow || length > sizeof(buffer) - used) {
      overflow = true;
      return 0;
    }
    memcpy(buffer + used, data, length);
    used += length;
    return length;
  }
  char buffer[REPLY_BYTES];
  size_t used = 0;
  bool overflow = false;
  bool prefix_lines = false;
  bool at_line_start = true;
};

// The foreground serializes command handling. The logger and BLESerial emit
// background diagnostics as one write per line, including from BLE callbacks.
CommandReply command_reply;
class DiagnosticQueue : public Print {
public:
  size_t write(uint8_t byte) override { return write(&byte, 1); }
  size_t write(const uint8_t* data, size_t length) override {
    Line line{};
    if (length && length <= sizeof(line.text) && data[length - 1] == '\n') {
      memcpy(line.text, data, length);
      line.length = length;
      if (lines.push(line)) return length;
    }
    ++dropped;
    return 0;
  }

  void drain(OutputQueue& queue) {
    Line line;
    if (lines.peek(line) && queue.capacity() - queue.available() >= REPLY_BYTES + line.length) {
      queue.push(line.text, line.length);
      lines.consume();
    }
  }

  uint32_t droppedLines() const { return dropped.load(); }

private:
  struct Line { char text[300]; size_t length; };
  RingBuffer<Line, 8> lines;
  std::atomic<uint32_t> dropped{0};
};
DiagnosticQueue diagnostics;

/* ============================================================================================================================ */
// Limits derived from system info and settings
/* ============================================================================================================================ */

// The acquisition rate is limited by the ADC. Link limits are estimates for streaming the resulting rows.
// For a selected output rate the bin size then has to be chosen so that
//   channels * out_rate * bin_size is within min_adc_rate..max_adc_rate    (ADC rate)
//   channels * bin_size fits in one DMA frame                              (frame size)
// A high output rate therefore needs a small bin size, a low output rate a large one.

// Characters of one output line, estimated
// Values per output line: one per thermistor in full bridge mode, one per ADC channel in half bridge mode
uint32_t valuesPerLine(const Settings& s) { return s.mode == MODE_HALF_BRIDGE ? s.channels : s.channels / 2; }
uint32_t serialLineChars(const Settings& s) { return valuesPerLine(s) * M_LINE_CHARS_PER_VALUE + 2; }

// Name of the selected link with the lowest estimated throughput.
const char* linkName(const Settings& s) {
  const bool usb_on = s.data_out & DATA_OUT_USB, ble_on = s.data_out & DATA_OUT_BLE;
  if (usb_on && ble_on) return (s.ble_bps < s.usb_bps) ? "BLE" : "USB";
  if (ble_on) return "BLE";
  if (usb_on) return "USB";
  return "no output enabled, no";
}

// Estimated lines per second all selected links can carry.
uint32_t maxLinesPerSecond(const Settings& s) {
  uint32_t bps = 0xFFFFFFFFUL;                                      // no link enabled: no limit
  if ((s.data_out & DATA_OUT_USB) && s.usb_bps < bps) bps = s.usb_bps;   // by_serial_USB
  if ((s.data_out & DATA_OUT_BLE) && s.ble_bps < bps) bps = s.ble_bps;   // by_serial_BLE
  return bps / serialLineChars(s);
}

// Largest acquisition rate for the selected channels at bin size 1.
uint32_t maxOutRate(const Settings& s) {
  return SYS.max_adc_rate / s.channels;
}
// Smallest output rate for the selected channels: the ADC must reach its minimum rate with the largest bin that fits a frame
uint32_t minOutRate(uint8_t channels) {
  uint32_t denom = channels * (SYS.max_frame_samples / channels);
  return max<uint32_t>(1, (SYS.min_adc_rate + denom - 1) / denom);
}
// Largest bin size for the selected channels and output rate
uint32_t maxBinSize(uint8_t channels, uint32_t out_rate) {
  uint32_t by_frame = SYS.max_frame_samples / channels;
  uint32_t by_rate  = SYS.max_adc_rate / (channels * out_rate);
  return min(by_frame, by_rate);
}
// Smallest bin size for the selected channels and output rate
uint32_t minBinSize(uint8_t channels, uint32_t out_rate) {
  uint32_t denom = channels * out_rate;
  return max<uint32_t>(1, (SYS.min_adc_rate + denom - 1) / denom);
}

// Checks everything except the bin size. Returns nullptr if fine, otherwise the reason.
const char* rateError(const Settings& s) {
  if (s.channels != 2 && s.channels != 4 && s.channels != 6) return "channels must be 2, 4 or 6";
  if (s.channels > SYS.max_adc_channels)                     return "this board does not have that many ADC channels";
  if (s.i2c && s.channels > SYS.max_adc_channels_i2c)        return "this many channels need I2C turned off (w0)";
  if (s.atten > 3)                                           return "attenuation must be 0..3";
  if (s.mode < MODE_RESISTANCE || s.mode > MODE_HALF_BRIDGE)  return "output mode must be 1..4";
  if (s.data_out > DATA_OUT_ALL)                             return "data output must be 0..3";
  if (s.out_rate > maxOutRate(s))                            return "output rate is too high for the ADC";
  if (s.out_rate < minOutRate(s.channels))                   return "output rate is too low for the ADC of this board";
  return nullptr;
}

// Checks everything. Returns nullptr if the settings can run, otherwise the reason they can not.
const char* configError(const Settings& s) {
  const char* err = rateError(s);
  if (err) return err;
  if (s.bin_size > maxBinSize(s.channels, s.out_rate))       return "bin size is too large for this output rate and channel count";
  if (s.bin_size < minBinSize(s.channels, s.out_rate))       return "bin size is too small for this output rate and channel count";
  return nullptr;
}

// Moves the bin size into the allowed range for the selected channels and output rate. Call only if rateError() is clean.
void fitBinSize(Settings& s) {
  s.bin_size = constrain(s.bin_size, minBinSize(s.channels, s.out_rate), maxBinSize(s.channels, s.out_rate));
}

void printLimits(Print& output, int level, const Settings& s) {
  replyLine(output, level, "  Acquisition rate %lu..%lu Hz at %u channels",
        (unsigned long)minOutRate(s.channels), (unsigned long)maxOutRate(s), s.channels);
  if (s.data_out) replyLine(output, level, "  Estimated %s streaming limit: %lu lines/s",
                        linkName(s), (unsigned long)maxLinesPerSecond(s));
  if (rateError(s)) return;   // no bin size range without a valid rate
  replyLine(output, level, "  Bin size    %lu..%lu at %u Hz output rate",
        (unsigned long)minBinSize(s.channels, s.out_rate), (unsigned long)maxBinSize(s.channels, s.out_rate), s.out_rate);
}

/* ============================================================================================================================ */
// Settings handling
/* ============================================================================================================================ */

void setDefaults(Settings& s) {
  s = {};
  s.mode     = DEFAULT_MODE;
  s.autostart = 1;
  s.channels = SYS.default_adc_channels;
  s.i2c      = DEFAULT_I2C;
  s.i2c_fast = 1;
  s.oled_contrast = DEFAULT_OLED_CONTRAST;
  s.out_rate = DEFAULT_OUT_RATE;
  s.bin_size = DEFAULT_BIN_SIZE;
  s.usb_decimation = s.ble_decimation = DEFAULT_DECIMATION;
  s.usb_bps  = SYS.usb_default_bps;
  s.ble_bps  = SYS.ble_default_bps;
  s.data_out = DEFAULT_DATA_OUT;
  s.log_level = DEFAULT_LOG_LEVEL;
  strlcpy(s.ble_name, BLE_NAME, sizeof(s.ble_name));
  s.ble_en   = true;
  s.ble_mode = BLE_MODE_DEFAULT;
  s.ble_pwr  = BLE_PWR_AUTO;
  s.serial_baud = BAUDRATE;
  s.atten    = DEFAULT_ATTEN;
  s.v_in     = DEFAULT_V_IN;
  for (int ch = 0; ch < 3; ch++) for (int i = 0; i < 3; i++) s.r[ch][i] = DEFAULT_R[ch][i];
  s.sh[0] = DEFAULT_A_COEFF; s.sh[1] = DEFAULT_B_COEFF; s.sh[2] = DEFAULT_C_COEFF;
}

bool syncI2c();   // start or stop battery gauge and display to match the I2C setting
bool startI2c();
bool setPanelClock(uint32_t hz);
bool setOledContrast(uint8_t contrast);

uint32_t panelClockHz(const Settings& s) {
  return s.i2c_fast ? PANEL_I2C_FAST_HZ : PANEL_I2C_STANDARD_HZ;
}

bool restoreSettings(const Settings& previous, bool was_running) {
  stopMeasurement();
  settings = previous;
  const bool i2c_restored = syncI2c();
  const bool adc_restored = !was_running || (i2c_restored && startMeasurement());
  return adc_restored && i2c_restored;
}

// Try new settings. When stopped they take effect at the next start, otherwise the ADC is restarted.
// With fit_bin the bin size is moved into the allowed range if the new rate or channels need it,
// otherwise the bin size is checked as given. On failure the previous settings stay in place.
bool applySettings(Print& output, Settings candidate, bool fit_bin = true) {
  const char* err = fit_bin ? rateError(candidate) : configError(candidate);
  if (!err && fit_bin) {
    const uint16_t wanted = candidate.bin_size;
    fitBinSize(candidate);
    if (candidate.bin_size != wanted) replyLine(output, LOG_LEVEL_INFO, "Bin size changed from %u to %u to fit the output rate", wanted, candidate.bin_size);
    err = configError(candidate);
  }
  if (err) {
    last_failure = err;
    replyLine(output, LOG_LEVEL_ERROR, "Settings rejected: %s", err);
    printLimits(output, LOG_LEVEL_ERROR, candidate);
    return false;
  }
  const Settings previous = settings;
  const bool was_running = measurement_running;
  settings = candidate;
  if (previous.i2c && !candidate.i2c && !syncI2c()) {
    settings = previous;
    startI2c();
    last_failure = "I2C stop failed; ADC settings preserved";
    replyLine(output, LOG_LEVEL_ERROR, "%s", last_failure);
    return false;
  }
  const bool bridge_changed = (previous.mode == MODE_HALF_BRIDGE) != (candidate.mode == MODE_HALF_BRIDGE);
  const bool adc_changed = previous.channels != candidate.channels || bridge_changed || previous.out_rate != candidate.out_rate ||
                           previous.bin_size != candidate.bin_size || previous.atten != candidate.atten;
  if (was_running && adc_changed && !startMeasurement()) {
    last_failure = restoreSettings(previous, was_running) ? "ADC restart failed; previous configuration restored" :
                                                           "ADC restart failed; previous hardware recovery incomplete";
    replyLine(output, LOG_LEVEL_ERROR, "%s", last_failure);
    return false;
  }
  if (previous.mode != candidate.mode || previous.channels != candidate.channels) {
    last_value_count = 0;
  }
  if (previous.v_in != candidate.v_in || memcmp(previous.r, candidate.r, sizeof(previous.r)) ||
      memcmp(previous.sh, candidate.sh, sizeof(previous.sh))) last_value_count = 0;
  if (previous.usb_decimation != candidate.usb_decimation || ((previous.data_out ^ candidate.data_out) & DATA_OUT_USB)) {
    usb_rows_until_telemetry = 0;
  }
  if (previous.ble_decimation != candidate.ble_decimation || ((previous.data_out ^ candidate.data_out) & DATA_OUT_BLE)) {
    ble_rows_until_telemetry = 0;
  }
  if (!syncI2c()) {
    const char* panel_failure = last_failure;
    const bool restored = restoreSettings(previous, was_running);
    replyLine(output, LOG_LEVEL_ERROR, "%s; %s", panel_failure,
              restored ? "previous configuration restored" : "previous hardware recovery incomplete");
    last_failure = restored ? panel_failure : "Panel settings failed; previous hardware recovery incomplete";
    return false;
  }
  return true;
}

// Non volatile storage
// --------------------
constexpr bool isPrintableBleName(const char* name, size_t length) {
  if (length == 0) return false;
  for (size_t i = 0; i < length; ++i) {
    if (name[i] < ' ' || name[i] > '~') return false;
  }
  return true;
}

static_assert(sizeof(BLE_NAME) - 1 <= BLE_NAME_LIMIT &&
              isPrintableBleName(BLE_NAME, sizeof(BLE_NAME) - 1),
              "Factory BLE name must contain 1 to 21 printable ASCII characters");
const char* profileError(const Settings& s) {
  if (const char* error = configError(s)) return error;
  if (s.autostart > 1 || s.i2c > 1 || s.i2c_fast > 1 || s.ble_en > 1) return "invalid on/off setting";
  if (s.legacy_half_bridge != 0) return "invalid reserved bridge byte";
  if (s.log_level > LOG_LEVEL_NONE) return "invalid log level";
  if (!s.usb_decimation || !s.ble_decimation) return "invalid telemetry decimation";
  if (s.usb_bps < 500 || s.usb_bps > 4000000 || s.ble_bps < 500 || s.ble_bps > 4000000) return "invalid link estimate";
  const size_t name_length = strnlen(s.ble_name, sizeof(s.ble_name));
  if (name_length == sizeof(s.ble_name) || !isPrintableBleName(s.ble_name, name_length)) return "invalid BLE name";
  if (s.ble_mode > 3 ||
      (s.ble_pwr != BLE_PWR_AUTO && (s.ble_pwr < BLE_PWR_MIN || s.ble_pwr > BLE_PWR_MAX))) return "invalid BLE settings";
  if (s.serial_baud < 9600 || s.serial_baud > 2000000) return "invalid UART baud rate";
  if (s.v_in < 1000 || s.v_in > 5000) return "invalid bridge supply";
  for (const auto& bridge : s.r) {
    for (int32_t resistance : bridge) {
      if (resistance < 1 || resistance > MAX_BRIDGE_RESISTOR) return "invalid bridge resistance";
    }
  }
  for (float coefficient : s.sh) {
    if (!isfinite(coefficient) || coefficient == 0.0f) return "invalid Steinhart-Hart coefficient";
  }
  return nullptr;
}

bool writeProfile(const SavedProfile& profile) {
  Preferences prefs;
  if (!prefs.begin(PROFILE_NAMESPACE, false)) return false;
  return prefs.putBytes(PROFILE_KEY, &profile, sizeof(profile)) == sizeof(profile);
}

bool saveSettings() {
  if (profileError(settings)) return false;
  return writeProfile({PROFILE_VERSION, settings});
}

ProfileSource readLegacySettings(Settings& s) {
  Preferences prefs;
  if (!prefs.begin(LEGACY_NAMESPACE, true)) return ProfileSource::Defaults;   // namespace does not exist yet
  if (prefs.getUShort("schema", 0) != 2) { prefs.end(); return ProfileSource::Invalid; }
  s.mode     = prefs.getUChar("mode", s.mode);
  s.channels = prefs.getUChar("chan", s.channels);
  const bool half_bridge = prefs.getBool("hb", false);
  s.i2c      = prefs.getBool("i2c", s.i2c);
  s.out_rate = prefs.getUShort("rate", s.out_rate);
  s.bin_size = prefs.getUShort("bin", s.bin_size);
  s.atten    = prefs.getUChar("atten", s.atten);
  s.usb_bps  = prefs.getUInt("usb_bps", s.usb_bps);
  s.ble_bps  = prefs.getUInt("ble_bps", s.ble_bps);
  s.data_out = prefs.getUChar("dout", s.data_out);
  s.log_level = prefs.getUChar("loglvl", s.log_level);
  if (prefs.isKey("ble_name") && !prefs.getString("ble_name", s.ble_name, sizeof(s.ble_name))) {
    return ProfileSource::Invalid;
  }
  s.ble_en   = prefs.getBool("ble_en", s.ble_en);
  s.ble_mode = prefs.getUChar("ble_mode", s.ble_mode);
  s.ble_pwr  = prefs.getChar("ble_pwr", s.ble_pwr);
  s.serial_baud = prefs.getUInt("baud", s.serial_baud);
  s.v_in     = prefs.getInt("vin", s.v_in);
  char key[8];
  for (int ch = 0; ch < 3; ch++) for (int i = 0; i < 3; i++) {
    snprintf(key, sizeof(key), "r%d%d", ch + 1, i + 1);
    s.r[ch][i] = prefs.getInt(key, s.r[ch][i]);
  }
  s.sh[0] = prefs.getFloat("sh_a", s.sh[0]);
  s.sh[1] = prefs.getFloat("sh_b", s.sh[1]);
  s.sh[2] = prefs.getFloat("sh_c", s.sh[2]);
  prefs.end();
  if (s.mode > MODE_TEMPERATURE) return ProfileSource::Invalid;
  if (half_bridge) s.mode = MODE_HALF_BRIDGE;
  else if (s.mode == 0) s.mode = MODE_VOLTAGE;
  if (profileError(s)) return ProfileSource::Invalid;
  return ProfileSource::Legacy;
}

ProfileSource readSettings(Settings& result, bool& ble_name_shortened) {
  ble_name_shortened = false;
  Settings candidate{};
  setDefaults(candidate);
  Preferences prefs;
  ProfileSource source;
  if (prefs.begin(PROFILE_NAMESPACE, true) && prefs.isKey(PROFILE_KEY)) {
    SavedProfile profile{};
    const size_t length = prefs.getBytesLength(PROFILE_KEY);
    if ((length != sizeof(profile) && length != PROFILE_V3_BYTES) ||
        prefs.getBytes(PROFILE_KEY, &profile, length) != length) return ProfileSource::Invalid;
    if (profile.version == 0) return ProfileSource::Defaults; // Pc prevents importing the same legacy profile again.
    if (profile.version == 3 && length == PROFILE_V3_BYTES) {
      profile.settings.usb_decimation = profile.settings.ble_decimation = DEFAULT_DECIMATION;
    } else if ((profile.version == 4 || profile.version == 5) && length == PROFILE_V4_V5_BYTES) {
      if (profile.version == 4) profile.settings.ble_decimation = profile.settings.usb_decimation;
    } else if ((profile.version != 6 && profile.version != PROFILE_VERSION) || length != sizeof(profile)) {
      return ProfileSource::Invalid;
    }
    if (profile.version < 6) {
      profile.settings.i2c_fast = candidate.i2c_fast;
      profile.settings.oled_contrast = candidate.oled_contrast;
    }
    if (profile.version < PROFILE_VERSION) {
      auto& saved = profile.settings;
      if (saved.mode < MODE_RESISTANCE || saved.mode > MODE_VOLTAGE || saved.legacy_half_bridge > 1) {
        return ProfileSource::Invalid;
      }
      if (saved.legacy_half_bridge) saved.mode = MODE_HALF_BRIDGE;
      saved.legacy_half_bridge = 0;
    }
    if (profileError(profile.settings)) return ProfileSource::Invalid;
    candidate = profile.settings;
    source = ProfileSource::Saved;
  } else {
    source = readLegacySettings(candidate);
  }
  if (source == ProfileSource::Legacy || source == ProfileSource::Saved) {
    ble_name_shortened = strlen(candidate.ble_name) > BLE_NAME_LIMIT;
    candidate.ble_name[BLE_NAME_LIMIT] = '\0';
    result = candidate;
  }
  return source;
}

bool clearSettings() {
  return writeProfile({}); // A cleared profile leaves the legacy namespace available to the legacy firmware.
}

/* ============================================================================================================================ */
// ADC configuration and start / stop
/* ============================================================================================================================ */

void stopMeasurement() {
  TemperatureAdc::stop();
  measurement_running = false;
  last_value_count = 0;
}

bool startMeasurement() {
  last_value_count = 0;
  usb_rows_until_telemetry = ble_rows_until_telemetry = 0;
  const TemperatureAdc::Config config = {
    SYS.adc_map,
    settings.channels,
    settings.out_rate,
    settings.bin_size,
    SYS.adc_bit_width,
    ATTEN_TABLE[settings.atten].value,
    settings.mode == MODE_HALF_BRIDGE,
  };
  measurement_running = !configError(settings) && TemperatureAdc::start(config);
  if (!measurement_running) last_failure = "ADC start failed";
  return measurement_running;
}

/* ============================================================================================================================ */
// Data output
// Output lines are formatted once and copied into one ring buffer per link, so a slow or absent link
// (e.g. no BLE client) can not stall the other one. The main loop moves the buffered bytes to the links
// without blocking. If a link can not keep up its buffer fills and complete lines are dropped (and counted).
/* ============================================================================================================================ */

bool queueTelemetryRecord(OutputQueue& queue, const char* line, size_t len);
bool queueTelemetryRecord(OutputQueue& queue, const char* line, size_t len) {
  return queue.capacity() - queue.available() >= REPLY_BYTES + len && queue.push(line, len) == len;
}

void refreshUsbSession() {
  const bool connected = static_cast<bool>(Serial);
  if (connected == usb_telemetry_connected) return;
  usb_telemetry_connected = connected;
  usb_rows_until_telemetry = 0;
  if (!connected) {
    usb_out_buff.clear();
    serial_lr.reset();
  }
}

bool bleSessionReady() {
  return ble_on && !ble_waiting_for_disconnect && ble.isSubscribed() &&
         ble_session_changes.load() == handled_ble_session;
}

uint8_t telemetryLinks() {
  if (!data_reporting || !measurement_running) return 0;
  const bool usb_enabled = !shutdownPending() &&
                           !(pending_action == CommandAction::ApplyProfile && action_source == CommandSource::Usb) &&
                           usb_telemetry_connected;
  const bool ble_enabled = pending_action == CommandAction::None && bleSessionReady();
  const uint8_t links = (usb_enabled ? DATA_OUT_USB : 0) | (ble_enabled ? DATA_OUT_BLE : 0);
  return links & settings.data_out;
}

bool batchBleTelemetry() {
  return !ble_reply_through && (telemetryLinks() & DATA_OUT_BLE) &&
         settings.out_rate > BLE_BATCH_MIN_ROWS_PER_SEC * settings.ble_decimation;
}

void printTelemetryHeaders(Print& output) {
  const char* field = "thermistor";
  const char* unit = "degC";
  if (settings.mode == MODE_HALF_BRIDGE) {
    field = "adc";
    unit = "mV";
  } else if (settings.mode == MODE_VOLTAGE) {
    field = "bridge_diff";
    unit = "mV";
  } else if (settings.mode == MODE_RESISTANCE) {
    unit = "ohm";
  }

  char header[128] = "TEMPERATURE_FIELDS";
  size_t length = strlen(header);
  const uint32_t fields = valuesPerLine(settings);
  for (uint32_t i = 0; i < fields; ++i) {
    const size_t room = sizeof(header) - length;
    const int written = snprintf(header + length, room, ",%s_%u_%s", field, (unsigned)(i + 1), unit);
    if (written < 0 || static_cast<size_t>(written) >= room) {
      replyLine(output, REPLY_QUERY, "Telemetry header unavailable.");
      return;
    }
    length += written;
  }
  replyLine(output, REPLY_QUERY, "%s", header);
}

bool telemetryRowDue(uint8_t factor, uint8_t& until_next) {
  if (until_next) {
    --until_next;
    return false;
  }
  until_next = factor - 1;
  return true;
}

void setDataReporting(bool enabled) {
  if (enabled != data_reporting) {
    usb_rows_until_telemetry = ble_rows_until_telemetry = 0;
  }
  data_reporting = enabled;
}

// Append samples in the same queue as command replies.
void queueLine(uint8_t links, const char* line, size_t len) {
  if (links & DATA_OUT_USB) {
    if (!queueTelemetryRecord(usb_out_buff, line, len)) ++usb_lines_dropped;
  }
  if ((links & DATA_OUT_BLE) && bleSessionReady()) {
    if (!queueTelemetryRecord(ble_out_buff, line, len)) ++ble_lines_dropped;
  }
}

// Move buffered bytes to the links, as much as they accept right now
void drainUsb() {
  if (!Serial || !usb_out_buff.available()) return;
  const int room = Serial.availableForWrite();
  if (room <= 0) return;
  char chunk[OUT_CHUNK_BYTES];
  const size_t pending = usb_out_buff.peek(chunk, min(static_cast<size_t>(room), sizeof(chunk)));
  if (pending) usb_out_buff.consume(Serial.write(reinterpret_cast<const uint8_t*>(chunk), pending));
}

void drainBle() {
  const size_t queued = ble_out_buff.available();
  if (!queued) {
    ble_batch_started_us = 0;
    return;
  }
  if (!bleSessionReady()) return;

  // At higher row rates, wait briefly to send several rows in one notification.
  // Drain through a queued reply immediately, in the original FIFO order.
  if (batchBleTelemetry()) {
    const uint32_t now = micros();
    if (!ble_batch_started_us) ble_batch_started_us = now;
    if (queued < BLE_BATCH_BYTES && now - ble_batch_started_us < BLE_BATCH_MAX_WAIT_US) return;
  }
  if (!ble.writeReady()) return;
  char chunk[OUT_CHUNK_BYTES];
  const size_t pending = ble_out_buff.peek(chunk, min(ble.writeAvailable(), sizeof(chunk)));
  if (pending) {
    const size_t sent = ble.writeNonBlocking(reinterpret_cast<const uint8_t*>(chunk), pending);
    ble_out_buff.consume(sent);
    ble_reply_through -= min(ble_reply_through, sent);
    if (sent == queued) ble_batch_started_us = 0;
    ble_bytes_sent += sent;
    if (sent) ble_session_wrote = true;
  }
}

const char* bleModeName(int mode) {
  static const char* const names[4] = {"Fast", "LowPower", "LongRange", "Balanced"};
  return names[mode & 3];
}

// Starts the BLE serial link: advertising and the command and data service. ble_on tells if it runs.
bool bleStart(const BleRadioConfig& config) {
  if (ble_on) return true;
  // Keep TX in the foreground so session cleanup runs before the BLE pump.
  // Polling also works on the single-core C5.
  ble.setPumpMode(BLESerial::PumpMode::Polling);
  ble.setDiagnosticOutput(diagnostics);
  ble.setOnClientDisconnect([](const std::string&, uint16_t) {
    ++ble_peer_disconnects;
    ++ble_session_changes;
  });
  ble.setOnSubscribeChanged([](bool subscribed) { if (!subscribed) ++ble_session_changes; });
  static const BLESerial::Mode modes[4] = {BLESerial::Mode::Fast, BLESerial::Mode::LowPower, BLESerial::Mode::LongRange, BLESerial::Mode::Balanced};
  ble_on = ble.begin(modes[config.mode], config.name, BLESerial::Security::None);
  if (!ble_on) { ble.end(); return false; }   // release partial initialization
  active_ble_config = config;
  if (config.power != BLE_PWR_AUTO && !NimBLEDevice::setPower(config.power, PWR_ALL)) {
    active_ble_config.power = BLE_PWR_AUTO;
    LOGE("Failed to apply BLE transmit power %d dBm", (int)config.power);
    return false;
  }
  return true;
}

bool bleStart() {
  BleRadioConfig config{};
  strlcpy(config.name, settings.ble_name, sizeof(config.name));
  config.mode = settings.ble_mode;
  config.power = settings.ble_pwr;
  return bleStart(config);
}

// Stops the BLE serial link completely: a connected client is disconnected and the radio is switched off.
void bleStop() {
  if (ble_on) ble.end();
  ble_on = false;
  ble_out_buff.clear();
  ble_batch_started_us = 0;
  ble_reply_through = 0;
  ble_lr.reset();
  ble_rows_until_telemetry = 0;
  handled_ble_session = ble_session_changes.load();
  handled_ble_disconnects = ble_peer_disconnects.load();
  ble_waiting_for_disconnect = ble_session_wrote = false;
}

void requestBlePeerClose() {
  ble_waiting_for_disconnect = true;
  ble_close_requested_ms = millis();
  if (!ble.disconnectClient()) LOGW("BLE peer disconnect failed, retrying");
}

void refreshBleSession() {
  const uint32_t changes = ble_session_changes.load();
  if (changes != handled_ble_session) {
    handled_ble_session = changes;
    const uint32_t disconnects = ble_peer_disconnects.load();
    const bool peer_disconnected = disconnects != handled_ble_disconnects;
    handled_ble_disconnects = disconnects;
    ble_lr.reset();
    ble_out_buff.clear();
    ble_batch_started_us = 0;
    ble_reply_through = 0;
    ble_rows_until_telemetry = 0;
    if (!ble_on) return;
    for (size_t unread = ble.getRxUsed(); unread && ble.read() >= 0; --unread) {}
    ble.discardPendingTx();

    if (peer_disconnected || !ble.isConnected()) {
      ble_waiting_for_disconnect = false;
    } else if (ble_session_wrote) {
      // The controller may still have notifications accepted before the
      // unsubscribe. Only closing the connection clears that backlog.
      if (!ble_waiting_for_disconnect) requestBlePeerClose();
    }
    ble_session_wrote = false;
  }

  if (ble_waiting_for_disconnect && millis() - ble_close_requested_ms >= BLE_PEER_CLOSE_RETRY_MS) {
    ble_close_requested_ms = millis();
    ble.disconnectClient();
  }
}

void scheduleAction(CommandAction action, CommandSource source);
void scheduleAction(CommandAction action, CommandSource source) {
  pending_action = action;
  action_source = source;
  action_started_ms = millis();
  action_closing_peer = false;
}

void applyPendingProfile();
void finishShutdown(bool sleep);
bool wakeButtonReleased();

bool shutdownPending() {
  return pending_action == CommandAction::Reboot || pending_action == CommandAction::Sleep;
}

void serviceCommandAction() {
  if (pending_action == CommandAction::None) return;
  const uint32_t elapsed_ms = millis() - action_started_ms;
  const bool source_waiting = action_source == CommandSource::Usb ? usb_out_buff.available() != 0 :
      ble_on && ble.isSubscribed() && (ble_out_buff.available() || ble.getTxUsed());
  if (!action_closing_peer) {
    if (pending_action == CommandAction::Sleep && elapsed_ms < SLEEP_NOTICE_MS) return;
    if (source_waiting && elapsed_ms < COMMAND_DRAIN_MS) return;
    if (ble_on && (ble.isConnected() || ble_waiting_for_disconnect)) {
      action_closing_peer = true;
      action_started_ms = millis();
      if (!ble_waiting_for_disconnect) requestBlePeerClose();
      return;
    }
  } else if (ble_waiting_for_disconnect || ble.isConnected()) {
    if (elapsed_ms < BLE_ACTION_CLOSE_MS) return;
    ble_waiting_for_disconnect = false;
    bool force_close = pending_action == CommandAction::Sleep && sleep_low_battery;
#if defined(CONFIG_IDF_TARGET_ESP32C5)
    // NimBLE stops any remaining connection as part of controller shutdown.
    // Let an explicit radio stop or restart proceed after the peer-close grace period.
    force_close |= pending_action == CommandAction::StopBle || pending_action == CommandAction::RestartBle;
#endif
    if (force_close) {
      LOGW("BLE peer close timed out; stopping the radio");
    } else {
      if (shutdownPending()) display_update_requested = true;
      if (pending_action == CommandAction::ApplyProfile) last_profile_result = "Canceled before applying: BLE peer did not disconnect";
      pending_action = CommandAction::None;
      last_failure = "Action canceled: BLE peer did not disconnect";
      LOGE("%s", last_failure);
      return;
    }
  }

#if !defined(CONFIG_IDF_TARGET_ESP32C5)
  // EXT0 is level-triggered. Keep the shutdown pending until the press ends.
  if (pending_action == CommandAction::Sleep && !sleep_low_battery && !wakeButtonReleased()) return;
#endif
  const CommandAction action = pending_action;
  pending_action = CommandAction::None;
  if (action == CommandAction::Sleep || action == CommandAction::Reboot) {
    finishShutdown(action == CommandAction::Sleep);
    return;
  }
  if (action == CommandAction::ApplyProfile) {
    applyPendingProfile();
    return;
  }
  bleStop();
  if (action == CommandAction::RestartBle) {
    if (!bleStart()) {
      last_failure = "BLE restart failed";
      LOGE("%s", last_failure);
    }
  }
}

/* ============================================================================================================================ */
// Information display (system info, settings, help)
/* ============================================================================================================================ */

const char* modeName(uint8_t mode) {
  switch (mode) {
    case MODE_VOLTAGE:     return "voltage difference in mV";
    case MODE_HALF_BRIDGE: return "half bridge, each ADC input in mV";
    case MODE_RESISTANCE:  return "thermistor resistance in Ohm";
    default:               return "temperature in C";
  }
}

void printLinkStatus(Print& output, bool usb) {
  if (usb) {
    replyLine(output, REPLY_QUERY, "  USB: %s, %u of %u bytes buffered, %lu lines dropped", (settings.data_out & DATA_OUT_USB) ? "on" : "off",
          (unsigned)usb_out_buff.available(), (unsigned)usb_out_buff.capacity(), (unsigned long)usb_lines_dropped);
    return;
  }
  if (ble_on) replyLine(output, REPLY_QUERY, "  BLE radio: %s, mode %s, TX advertising %d dBm, connection %d dBm", active_ble_config.name, bleModeName(active_ble_config.mode),
                    (int)NimBLEDevice::getPower(PWR_ADV), (int)NimBLEDevice::getPower(PWR_CONN));
  replyLine(output, REPLY_QUERY, "  BLE: radio %s, data link %s, %s, %u of %u bytes buffered, %lu lines dropped, %lu bytes sent, %lu stall disconnects",
        !ble_on ? "STOPPED" : ble.isConnected() ? "connected" : "ON (advertising)", (settings.data_out & DATA_OUT_BLE) ? "on" : "off",
        (ble_on && ble.isSubscribed()) ? "subscribed" : "not subscribed",
        (unsigned)ble_out_buff.available(), (unsigned)ble_out_buff.capacity(), (unsigned long)ble_lines_dropped, (unsigned long)ble_bytes_sent, (unsigned long)ble_stall_disconnects);
}

void printPanelTiming(Print& output, const char* operation, int64_t maximum_us) {
  if (maximum_us >= 0) {
    replyLine(output, REPLY_QUERY, "    %s: %llu us", operation, (unsigned long long)maximum_us);
  } else {
    replyLine(output, REPLY_QUERY, "    %s: unavailable (no samples)", operation);
  }
}

void printDriverDiagnostics(Print& output, const char* driver, const char* state, const DriverDiagnostics& status) {
  replyLine(output, REPLY_QUERY, "    %s: %s | failures: %lu", driver, state, (unsigned long)status.failures);
  if (status.operation) {
    replyLine(output, REPLY_QUERY, "      Last failed operation: %s (%s %d) | %s", status.operation,
              status.error.status, status.error.code, status.fault_active ? "awaiting recovery" : "recovered");
  }
}

constexpr uint32_t RESOURCE_SAMPLE_MS = 500;
constexpr uint32_t RESOURCE_HISTORY_MS = 10000;
constexpr size_t RESOURCE_HISTORY_SAMPLES = RESOURCE_HISTORY_MS / RESOURCE_SAMPLE_MS;
constexpr uint32_t RESOURCE_HEAP_CAPS = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

#if !CONFIG_FREERTOS_SMP && configGENERATE_RUN_TIME_STATS && INCLUDE_xTaskGetIdleTaskHandle && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER
#define TEMPERATURE_CPU_RUNTIME_STATS 1
#endif

struct ResourceSample {
  int64_t end_us;
  int64_t interval_us;
  uint32_t loop_passes;
#ifdef TEMPERATURE_CPU_RUNTIME_STATS
  float cpu_busy[configNUMBER_OF_CORES]{};
#endif
};

ResourceSample resource_history[RESOURCE_HISTORY_SAMPLES]{};
size_t next_resource_sample = 0;
uint32_t last_resource_sample_ms = 0;
int64_t resource_interval_start_us = 0;
uint32_t resource_loop_passes = 0;

void sampleSystemResources(uint32_t now_ms) {
  ++resource_loop_passes;
  if (resource_interval_start_us && now_ms - last_resource_sample_ms < RESOURCE_SAMPLE_MS) return;

  const int64_t now_us = esp_timer_get_time();
  const int64_t interval_us = now_us - resource_interval_start_us;
  ResourceSample sample{now_us, interval_us, resource_loop_passes};
#ifdef TEMPERATURE_CPU_RUNTIME_STATS
  static configRUN_TIME_COUNTER_TYPE previous_idle_us[configNUMBER_OF_CORES]{};
  for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
    const auto idle_us = ulTaskGetIdleRunTimeCounterForCore(core);
    const configRUN_TIME_COUNTER_TYPE idle_delta_us = idle_us - previous_idle_us[core];
    previous_idle_us[core] = idle_us;
    // Runtime is credited at context switches, so an idle delta can overrun one interval.
    if (interval_us > 0) {
      sample.cpu_busy[core] = 100.0f * (1.0f - std::min(1.0f, static_cast<float>(idle_delta_us) / interval_us));
    }
  }
#endif
  if (resource_interval_start_us && interval_us <= int64_t(RESOURCE_HISTORY_MS) * 1000) {
    resource_history[next_resource_sample] = sample;
    next_resource_sample = (next_resource_sample + 1) % RESOURCE_HISTORY_SAMPLES;
  }
  last_resource_sample_ms = now_ms;
  resource_interval_start_us = now_us;
  resource_loop_passes = 0;
}

void printSystemResources(Print& output) {
  const int64_t now_us = esp_timer_get_time();
  replyLine(output, REPLY_QUERY, "  Uptime                    : %llu s", (unsigned long long)(now_us / 1000000));
  replyLine(output, REPLY_QUERY, "  Internal 8-bit heap       : %zu bytes free | %zu minimum since boot | %zu largest free block",
            heap_caps_get_free_size(RESOURCE_HEAP_CAPS), heap_caps_get_minimum_free_size(RESOURCE_HEAP_CAPS),
            heap_caps_get_largest_free_block(RESOURCE_HEAP_CAPS));

  const int64_t cutoff_us = now_us - int64_t(RESOURCE_HISTORY_MS) * 1000;
  const auto& latest = resource_history[(next_resource_sample + RESOURCE_HISTORY_SAMPLES - 1) % RESOURCE_HISTORY_SAMPLES];
  if (!latest.end_us || latest.end_us <= cutoff_us) {
    replyLine(output, REPLY_QUERY, "  Loop rate and CPU history : waiting for a recent sample");
    return;
  }

  size_t samples = 0;
  int64_t total_us = 0;
  uint64_t total_passes = 0;
  const double latest_loop_hz = latest.loop_passes * 1000000.0 / latest.interval_us;
  double min_loop_hz = latest_loop_hz;
  double max_loop_hz = latest_loop_hz;
#ifdef TEMPERATURE_CPU_RUNTIME_STATS
  auto min_cpu = latest;
  auto max_cpu = latest;
#endif
  for (const auto& sample : resource_history) {
    if (!sample.end_us || sample.end_us <= cutoff_us) continue;
    ++samples;
    total_us += sample.interval_us;
    total_passes += sample.loop_passes;
    const double loop_hz = sample.loop_passes * 1000000.0 / sample.interval_us;
    min_loop_hz = std::min(min_loop_hz, loop_hz);
    max_loop_hz = std::max(max_loop_hz, loop_hz);
#ifdef TEMPERATURE_CPU_RUNTIME_STATS
    for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
      min_cpu.cpu_busy[core] = std::min(min_cpu.cpu_busy[core], sample.cpu_busy[core]);
      max_cpu.cpu_busy[core] = std::max(max_cpu.cpu_busy[core], sample.cpu_busy[core]);
    }
#endif
  }

  replyLine(output, REPLY_QUERY, "  Resource history          : last %lu s (%zu intervals), latest interval %.0f ms",
            (unsigned long)(RESOURCE_HISTORY_MS / 1000), samples, latest.interval_us / 1000.0);
  replyLine(output, REPLY_QUERY, "  Main loop rate            : %.0f passes/s average (%.0f..%.0f)",
            total_passes * 1000000.0 / total_us, min_loop_hz, max_loop_hz);
#ifdef TEMPERATURE_CPU_RUNTIME_STATS
  for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
    replyLine(output, REPLY_QUERY, "  CPU core %d busy           : %.1f%% latest (%.1f..%.1f%%)",
              static_cast<int>(core), latest.cpu_busy[core], min_cpu.cpu_busy[core], max_cpu.cpu_busy[core]);
  }
#else
  replyLine(output, REPLY_QUERY, "  CPU busy                  : unavailable with this FreeRTOS build");
#endif
}

bool adcFrameAllowsWait() {
  // The ADC configures one DMA frame for multiple bins when space permits.
  return ADC_WAIT_TICK_US <= ADC_WAIT_MAX_TICK_US &&
         TemperatureAdc::binsPerFrame() * configTICK_RATE_HZ >= ADC_WAIT_MIN_FRAME_TICKS * settings.out_rate;
}

void printAdcWaitStatus(Print& output) {
  const char* state = !adc_wait_enabled ? "off" : !measurement_running ? "on (ADC stopped)" :
                      !adcFrameAllowsWait() ? "on (timing guard, polling)" : "on";
  replyLine(output, REPLY_QUERY, "  ADC foreground wait      : %s | %lu us tick | %llu waits since boot",
            state, (unsigned long)ADC_WAIT_TICK_US, (unsigned long long)adc_wait_count);
}

void printSystemInfo(Print& output) {
  replyLine(output, REPLY_QUERY, "Temperature Firmware %s on %s", FIRMWARE_VERSION, SYS.name);
  printSystemResources(output);
  const char* profile = "factory defaults";
  if (boot_report.profile == ProfileSource::Legacy) profile = "schema-2 profile";
  else if (boot_report.profile == ProfileSource::Saved) profile = "saved profile";
  else if (boot_report.profile == ProfileSource::Invalid) profile = "factory defaults (saved profile rejected)";
  replyLine(output, REPLY_QUERY, "  Boot profile: %s | wake cause: %d | ADC: %s", profile, (int)boot_report.wake_reason,
        !boot_report.autostart ? "autostart off" : boot_report.adc_started ? "started" : "start failed");
  replyLine(output, REPLY_QUERY, "  Boot BLE: %s | gauge: %s | OLED: %s",
        !boot_report.ble_requested ? "off" : boot_report.ble_started ? "started" : "start failed",
        boot_report.gauge_found ? "detected" : "unavailable", boot_report.display_found ? "detected" : "unavailable");
  replyLine(output, REPLY_QUERY, "  Panel now: gauge %s | OLED %s",
            !i2c_started ? "I2C off" : battery_available ? "online" : "unavailable (retrying)",
            !i2c_started ? "I2C off" : display_available ? "online" : "unavailable (retrying)");
  replyLine(output, REPLY_QUERY, "  Current: m%u %s | acquisition %s | A%u", settings.mode, modeName(settings.mode),
        measurement_running ? "running" : "stopped", settings.autostart);
  if (last_failure) replyLine(output, REPLY_QUERY, "  Last failure: %s", last_failure);
  if (last_profile_result) replyLine(output, REPLY_QUERY, "  Last live profile: %s", last_profile_result);
  replyLine(output, REPLY_QUERY, "  Driver status (failures since boot):");
  printDriverDiagnostics(output, "ADC", TemperatureAdc::isRunning() ? "running" : "stopped",
                         TemperatureAdc::driverDiagnostics());
  printDriverDiagnostics(output, "I2C", i2c_started ? "running" : "off", i2c_driver);
  const bool gauge_fresh = batterySampleState(micros()) == BatterySampleState::Fresh;
  const char* gauge_state = battery_available ? (gauge_fresh ? "sampling" : "waiting for fresh sample") : "retrying";
  printDriverDiagnostics(output, "MAX17048", i2c_started ? gauge_state : "I2C off", gauge_driver);
  printDriverDiagnostics(output, "SSD1306", !i2c_started ? "I2C off" :
                         display_available ? "online" : "retrying", oled_driver);
  replyLine(output, REPLY_QUERY, "  Bits per conversion       : %u", SYS.adc_bit_width);
  replyLine(output, REPLY_QUERY, "  Bytes per conversion result: %u", SYS.adc_result_bytes);
  replyLine(output, REPLY_QUERY, "  Max frame                 : %lu bytes = %lu samples", (unsigned long)SYS.max_frame_bytes, (unsigned long)SYS.max_frame_samples);
  replyLine(output, REPLY_QUERY, "  Total ADC rate            : %lu..%lu Hz", (unsigned long)SYS.min_adc_rate, (unsigned long)SYS.max_adc_rate);
  replyLine(output, REPLY_QUERY, "  ADC channels              : max %u, max %u with I2C on", SYS.max_adc_channels, SYS.max_adc_channels_i2c);
  const auto& adc_diagnostics = TemperatureAdc::statistics();
  replyLine(output, REPLY_QUERY, "  ADC accepted bins (run)   : %llu", (unsigned long long)adc_diagnostics.accepted_bins);
  if (measurement_running && adc_diagnostics.measured_window_us > 0) {
    replyLine(output, REPLY_QUERY, "  ADC bin rate              : %.2f measured / %u requested Hz (%.0f ms window)",
              1000000.0 * adc_diagnostics.measured_bins / adc_diagnostics.measured_window_us,
              settings.out_rate, adc_diagnostics.measured_window_us / 1000.0);
  } else {
    replyLine(output, REPLY_QUERY, "  ADC bin rate              : unavailable (%s), %u requested Hz",
              measurement_running ? "waiting for a full window" : "stopped", settings.out_rate);
  }
  if (adc_diagnostics.accepted_bins > 0) {
    replyLine(output, REPLY_QUERY, "  ADC last bin read age     : %.2f ms",
              (esp_timer_get_time() - adc_diagnostics.last_bin_us) / 1000.0);
  } else {
    replyLine(output, REPLY_QUERY, "  ADC last bin read age     : unavailable (no bins read)");
  }
  replyLine(output, REPLY_QUERY, "  ADC drain maxima          : %llu us start gap | %llu us read and conversion",
            (unsigned long long)adc_diagnostics.max_drain_gap_us, (unsigned long long)adc_diagnostics.max_drain_time_us);
  replyLine(output, REPLY_QUERY, "  ADC DMA pool overflow     : unavailable (AudioTools driver)");
  printAdcWaitStatus(output);
  if (i2c_started) {
    const uint32_t clock_hz = Wire.getClock();
    if (clock_hz) replyLine(output, REPLY_QUERY, "  I2C clock                 : %lu kHz active", (unsigned long)(clock_hz / 1000));
    else replyLine(output, REPLY_QUERY, "  I2C clock                 : unavailable");
  } else {
    replyLine(output, REPLY_QUERY, "  I2C clock                 : off (%lu kHz selected)",
              (unsigned long)(panelClockHz(settings) / 1000));
  }
  replyLine(output, REPLY_QUERY, "  Panel timing maxima since boot:");
  printPanelTiming(output, "Gauge register read", max_gauge_read_us);
  printPanelTiming(output, "OLED region transfer", max_oled_transfer_us);
  printPanelTiming(output, "Screen render", max_screen_render_us);
  replyLine(output, REPLY_QUERY, "  USB                       : %s, default %lu bytes/s", SYS.usb_native ? "native, baud rate ignored" : "UART bridge", (unsigned long)SYS.usb_default_bps);
  replyLine(output, REPLY_QUERY, "  BLE                       : default %lu bytes/s", (unsigned long)SYS.ble_default_bps);
  replyLine(output, REPLY_QUERY, "  Text line                 : about %lu chars at the selected channels", (unsigned long)serialLineChars(settings));
  replyLine(output, REPLY_QUERY, "  Nominal telemetry rates  : USB %.2f rows/s (Lsa%u), BLE %.2f rows/s (Lba%u)",
            (double)settings.out_rate / settings.usb_decimation, settings.usb_decimation,
            (double)settings.out_rate / settings.ble_decimation, settings.ble_decimation);
  replyLine(output, REPLY_QUERY, "Limits for the current settings:");
  printLimits(output, REPLY_QUERY, settings);
  replyLine(output, REPLY_QUERY, "Outputs:");
  replyLine(output, REPLY_QUERY, "  Reply losses: %lu | diagnostic drops: %lu | invalid telemetry rows: %lu",
            (unsigned long)replies_dropped, (unsigned long)diagnostics.droppedLines(),
            (unsigned long)formatted_lines_dropped);
  printLinkStatus(output, true);
  printLinkStatus(output, false);
}

void printSettings(Print& output, int level, const Settings& s) {
  replyLine(output, level, "  Autostart        : A%u (save with Ps)", s.autostart);
  replyLine(output, level, "  Output           : m%u, %s", s.mode, modeName(s.mode));
  replyLine(output, level, "  ADC channels     : %u = %u thermistors (c), I2C %s (w)", s.channels, s.channels / 2, s.i2c ? "on" : "off");
  replyLine(output, level, "  Panel settings   : I2C %lu kHz (%s), OLED contrast %u (Oc)",
            (unsigned long)(panelClockHz(s) / 1000), s.i2c_fast ? "LI" : "Li", s.oled_contrast);
  replyLine(output, level, "  Output rate      : %u Hz per thermistor (f)", s.out_rate);
  replyLine(output, level, "  Bin size         : %u samples averaged (n), ADC rate %lu Hz", s.bin_size, (unsigned long)s.channels * s.out_rate * s.bin_size);
  replyLine(output, level, "  Telemetry        : Lsa%u, Lba%u", s.usb_decimation, s.ble_decimation);
  replyLine(output, level, "  Attenuation      : %u = %s (g)", s.atten, ATTEN_TABLE[s.atten].range);
  replyLine(output, level, "  Data output      : USB %s, BLE %s (z)", (s.data_out & DATA_OUT_USB) ? "on" : "off", (s.data_out & DATA_OUT_BLE) ? "on" : "off");
  replyLine(output, level, "  USB limit        : %lu bytes/s (Lsu)", (unsigned long)s.usb_bps);
  replyLine(output, level, "  BLE limit        : %lu bytes/s (Lbu)", (unsigned long)s.ble_bps);
  replyLine(output, level, "  Serial baud rate : %lu (Ls, used after reboot)", (unsigned long)s.serial_baud);
  replyLine(output, level, "  BLE              : %s at boot (Lb), name %s (Lbn), mode %s (Lbm), power %s (Lbp)", s.ble_en ? "ON" : "OFF", s.ble_name, bleModeName(s.ble_mode),
        s.ble_pwr == BLE_PWR_AUTO ? "default of the mode" : (String(s.ble_pwr) + " dBm").c_str());
  replyLine(output, level, "  Log level        : %u (l) 0 debug, 1 info, 2 warning, 3 error, 4 critical, 5 none", s.log_level);
  replyLine(output, level, "  Vin              : %ld mV (v)", (long)s.v_in);
  for (int ch = 0; ch < s.channels / 2; ch++) {
    replyLine(output, level, "  Thermistor %d R1-3: %ld, %ld, %ld Ohm (r)", ch + 1, (long)s.r[ch][0], (long)s.r[ch][1], (long)s.r[ch][2]);
  }
  replyLine(output, level, "  Steinhart-Hart   : A=%.10e B=%.10e C=%.10e (h)", s.sh[0], s.sh[1], s.sh[2]);
}

bool profileChangesRadio(const Settings& candidate) {
  if (ble_on != bool(candidate.ble_en)) return true;
  return ble_on && (strcmp(active_ble_config.name, candidate.ble_name) != 0 ||
                    active_ble_config.mode != candidate.ble_mode || active_ble_config.power != candidate.ble_pwr);
}

bool applyLiveProfile(Print& output, const Settings& candidate) {
  const Settings previous = settings;
  const bool was_running = measurement_running;
  const bool was_ble_on = ble_on;
  const BleRadioConfig previous_radio = active_ble_config;
  const bool change_radio = profileChangesRadio(candidate);
  if (!applySettings(output, candidate, false)) {
    last_profile_result = "Rejected during ADC or panel configuration";
    return false;
  }

  if (change_radio) {
    bleStop();
    if (settings.ble_en && !bleStart()) {
      bleStop();
      const bool settings_restored = restoreSettings(previous, was_running);
      const bool radio_restored = !was_ble_on || bleStart(previous_radio);
      last_failure = settings_restored && radio_restored ? "Profile BLE start failed; previous configuration restored" :
                                                           "Profile BLE start failed; previous hardware recovery incomplete";
      last_profile_result = last_failure;
      replyLine(output, LOG_LEVEL_ERROR, "%s", last_failure);
      return false;
    }
  }
  logSetLevel(settings.log_level);
  last_profile_result = "Applied";
  return true;
}

void reportAppliedProfile(Print& output, bool defaults, bool name_shortened) {
  if (name_shortened) replyLine(output, LOG_LEVEL_WARN, "Saved BLE name shortened to '%s'", settings.ble_name);
  replyLine(output, LOG_LEVEL_INFO, "%s", defaults ? "Factory defaults loaded, use Ps to save them" : "Settings loaded");
}

void applyPendingProfile() {
  command_reply.clear();
  Print& output = action_source == CommandSource::Usb ? static_cast<Print&>(command_reply) : static_cast<Print&>(diagnostics);
  if (applyLiveProfile(output, pending_profile)) {
    reportAppliedProfile(output, pending_profile_defaults, pending_profile_name_shortened);
    if (action_source == CommandSource::Usb) printSettings(output, LOG_LEVEL_INFO, settings);
  }
  if (action_source == CommandSource::Usb) command_reply.enqueue(usb_out_buff);
}

void requestProfile(Print& output, CommandSource source, const Settings& candidate, bool defaults, bool name_shortened) {
  if (ble_on && profileChangesRadio(candidate)) {
    pending_profile = candidate;
    pending_profile_defaults = defaults;
    pending_profile_name_shortened = name_shortened;
    replyLine(output, LOG_LEVEL_INFO, "%s", source == CommandSource::Ble ?
              "Applying profile will close BLE. Check the result over USB or reconnect and send i." : "Applying profile with a BLE radio change");
    scheduleAction(CommandAction::ApplyProfile, source);
  } else if (applyLiveProfile(output, candidate)) {
    reportAppliedProfile(output, defaults, name_shortened);
    printSettings(output, LOG_LEVEL_INFO, settings);
  }
}

void printDataOutputSettings(Print& output, int level) {
  replyLine(output, level, "Continuous data display: %s | USB: %s | BLE: %s", data_reporting ? "ON" : "OFF",
        (settings.data_out & DATA_OUT_USB) ? "ON" : "OFF", (settings.data_out & DATA_OUT_BLE) ? "ON" : "OFF");
}

void printSettingsHeader(Print& output) {
  replyLine(output, REPLY_QUERY, "================================================================================");
  replyLine(output, REPLY_QUERY, "Current Settings:");
  replyLine(output, REPLY_QUERY, "================================================================================");
  replyLine(output, REPLY_QUERY, "Board: %s | Running: %s", SYS.name, measurement_running ? "YES" : "NO");
  printDataOutputSettings(output, REPLY_QUERY);
  const auto battery_state = batterySampleState(micros());
  if (battery_state == BatterySampleState::Fresh) {
    replyLine(output, REPLY_QUERY, "Battery: %.0f %%, %.2f V | Charge rate: %.1f %%/hr | Display: %s",
              cell_percent, cell_voltage, charge_rate_percent_per_hour, display_available ? "yes" : "no");
  } else {
    replyLine(output, REPLY_QUERY, "Battery: %s | Display: %s%s", battery_state == BatterySampleState::Stale ? "stale" : "unavailable",
              display_available ? "yes" : "no", settings.i2c ? "" : " (I2C off, w1 to enable)");
  }
  replyLine(output, REPLY_QUERY, "Battery limits: warning below %.0f %%, shutdown at %.2f V for %lu s, restart at %.2f V | USB power: %s",
        BATTERY_LOW_PERCENT, BATTERY_SHUTDOWN_VOLT, static_cast<unsigned long>(BATTERY_SHUTDOWN_HOLD_US / 1000000),
        BATTERY_RESTART_VOLT, USB_POWER_SENSE_PIN < 0 ? "unsensed" : externalPowerPresent() ? "present" : "absent");
  replyLine(output, REPLY_QUERY, "--------------------------------------------------------------------------------");
  printSettings(output, REPLY_QUERY, settings);
  replyLine(output, REPLY_QUERY, "================================================================================");
  replyLine(output, REPLY_QUERY, "Commands to reapply (one per line, after the [#] prefix):");
  if (!settings.i2c) replyLine(output, REPLY_QUERY, "w0");
  replyLine(output, REPLY_QUERY, "c%u", settings.channels);
  replyLine(output, REPLY_QUERY, "%s", settings.i2c_fast ? "LI" : "Li");
  replyLine(output, REPLY_QUERY, "Oc%u", settings.oled_contrast);
  if (settings.i2c) replyLine(output, REPLY_QUERY, "w1");
  replyLine(output, REPLY_QUERY, "m%u", settings.mode);
  replyLine(output, REPLY_QUERY, "f%u", settings.out_rate);
  replyLine(output, REPLY_QUERY, "n%u", settings.bin_size);
  replyLine(output, REPLY_QUERY, "g%u", settings.atten);
  replyLine(output, REPLY_QUERY, "v%ld", (long)settings.v_in);
  for (int ch = 0; ch < 3; ++ch) {
    replyLine(output, REPLY_QUERY, "r%d,%ld,%ld,%ld", ch + 1,
              (long)settings.r[ch][0], (long)settings.r[ch][1], (long)settings.r[ch][2]);
  }
  replyLine(output, REPLY_QUERY, "h%.9g,%.9g,%.9g", settings.sh[0], settings.sh[1], settings.sh[2]);
  replyLine(output, REPLY_QUERY, "A%u", settings.autostart);
  replyLine(output, REPLY_QUERY, "Lsa%u", settings.usb_decimation);
  replyLine(output, REPLY_QUERY, "Lba%u", settings.ble_decimation);
  replyLine(output, REPLY_QUERY, "Lsu%lu", (unsigned long)settings.usb_bps);
  replyLine(output, REPLY_QUERY, "Lbu%lu", (unsigned long)settings.ble_bps);
  replyLine(output, REPLY_QUERY, "Ls%lu", (unsigned long)settings.serial_baud);
  replyLine(output, REPLY_QUERY, "Lbn%s", settings.ble_name);
  replyLine(output, REPLY_QUERY, "l%u", settings.log_level);
}

int64_t cachedBinMaxAgeUs() {
  // DMA reads can return several bins at once, especially at low output rates.
  return std::max<int64_t>(1000000, 3000000LL * TemperatureAdc::binsPerFrame() / settings.out_rate);
}

void printTemperatureQuery(Print& output, bool status) {
  const int64_t limit_us = cachedBinMaxAgeUs();
  const int64_t age_us = esp_timer_get_time() - TemperatureAdc::statistics().last_bin_us;
  const char* state = settings.mode == MODE_HALF_BRIDGE ? "unavailable (half bridge)" :
                      !measurement_running ? "unavailable (acquisition stopped)" :
                      !last_value_count ? "unavailable (no current bin)" :
                      age_us > limit_us ? "stale" : "ready";
  if (status) {
    replyLine(output, REPLY_QUERY, "Ts: %s | %u thermistors | stale after %.0f ms", state, settings.channels / 2, limit_us / 1000.0);
    if (last_value_count) replyLine(output, REPLY_QUERY, "  Last bin read age %.2f ms", age_us / 1000.0);
    return;
  }
  if (settings.mode == MODE_HALF_BRIDGE || !measurement_running || !last_value_count || age_us > limit_us) {
    replyLine(output, REPLY_QUERY, "T: %s", state);
    return;
  }
  for (int ch = 0; ch < last_value_count; ++ch) {
    const int32_t resistance = calcres(last_bin_raw[ch], settings.v_in, settings.r[ch][0], settings.r[ch][1], settings.r[ch][2]);
    const float degrees = calctemp(resistance, settings.sh[0], settings.sh[1], settings.sh[2]);
    if (isfinite(degrees)) replyLine(output, REPLY_QUERY, "T%d: %.2f degC", ch + 1, degrees);
    else replyLine(output, REPLY_QUERY, "T%d: unavailable (invalid reading)", ch + 1);
  }
}

void helpMenu(Print& output) {
  static constexpr char border[] = "===================================================================================";
  static constexpr char rows[][sizeof(border)] = {
    "| GENERAL COMMANDS                       | DATA AND START/STOP                    |",
    "|----------------------------------------|----------------------------------------|",
    "| ?: show this help                      | z: toggle reporting on selected links  |",
    "| s: show current settings               | zS / zs: USB telemetry on / off        |",
    "| i: show boot report, status, limits    | zB / zb: BLE telemetry on / off        |",
    "| x: reboot                              | zA / za: both links on / off           |",
    "| Button: tap to change display page     | .: toggle measurement                  |",
    "|  hold 2 s to start sleep               | >: start measurement                   |",
    "|  press again to wake                   | <: stop measurement                    |",
    "| l / l<0-5>: show / set logger level    | H: show data field headers             |",
    "|  0 debug, 1 info, 2 warning, 3 error   | A / A0 / A1: show / disable / enable   |",
    "|  4 critical, 5 none                    |  acquisition autostart at boot         |",
    "|========================================|========================================|",
    "| PERSISTENCE                            | MEASUREMENT MODES                      |",
    "|----------------------------------------|----------------------------------------|",
    "| Ps: save current settings              | m: show selected mode and run state    |",
    "| Pl: load saved settings                | m0: stop, keep the selected mode       |",
    "| Pd: display saved settings             | m1: thermistor resistance (Ohm)        |",
    "| Pc: clear the saved profile            | m2: temperature (deg C, default)       |",
    "| Pr: apply factory defaults in RAM      | m3: bridge voltage difference (mV)     |",
    "|                                        | m4: half bridge (each ADC input, mV)   |",
    "|========================================|========================================|",
    "| ENGINEERING: ADC                       | ENGINEERING: BRIDGE CALIBRATION        |",
    "|----------------------------------------|----------------------------------------|",
    "| c2 / c4 / c6: number of ADC channels   | v<mV>: bridge supply, 1000..5000 mV    |",
    "| f<Hz>: output rate per thermistor      | r<th>,<R1>,<R2>,<R3>: resistors (Ohm)  |",
    "| n<bin>: ADC samples averaged per bin   |  th: thermistor number, 1..3           |",
    "| g<0-3>: ADC attenuation index          |  example: r1,9960,9970,9960            |",
    "|  see i for rate and bin limits         | h<A>,<B>,<C>: Steinhart-Hart coeffs    |",
    "| Lq / Lq0 / Lq1 / Lqd: ADC wait         |  example: h1.1e-3,2.37e-4,7.5e-8       |",
    "|========================================|========================================|",
    "| ENGINEERING: OLED                      | ENGINEERING: T                         |",
    "|----------------------------------------|----------------------------------------|",
    "| Panel uses I2C (w1)                    | T / Ts: cached temperature / status    |",
    "| Oc / Oc<0-255>: OLED contrast          |                                        |",
    "|========================================|========================================|",
    "| LINK: I2C                                                                       |",
    "|----------------------------------------|----------------------------------------|",
    "| w0 / w1: I2C bus off / on              | Li / LI: I2C 100 / 400 kHz             |",
    "|  c6 requires w0 on ESP32-S3            |                                        |",
    "|========================================|========================================|",
    "| LINK: USB                                                                       |",
    "|----------------------------------------|----------------------------------------|",
    "| Ls<baud>: boot UART, 9600..2000000     |                                        |",
    "|  save with Ps, ignored by native USB   |                                        |",
    "| Lsa / Lsa<n>: decimation 1..255        | Lsu / Lsu<bytes/s>: throughput est.    |",
    "| Lss: transport status                  | Lsr: show nominal row rate             |",
    "|========================================|========================================|",
    "| LINK: BLUETOOTH                                                                 |",
    "|----------------------------------------|----------------------------------------|",
    "| Lb / LB: BLE stop / start              | Lbm<0-3>: BLE mode (restarts BLE)      |",
    "| Lbn<name>: next start, 21 ASCII chars  |  0 Fast, 1 LowPower,                   |",
    "| Lbp<dBm>: TX power, -24..+9 dBm        |  2 LongRange, 3 Balanced               |",
    "| Lbpd: restore mode default power       |                                        |",
    "| Lba / Lba<n>: decimation 1..255        | Lbu / Lbu<bytes/s>: throughput est.    |",
    "| Lbs: transport status                  | Lbr: show nominal row rate             |",
    "| Lsu, Lbu: 500..4000000 bytes/s         |                                        |",
  };
  static_assert((sizeof(rows) / sizeof(rows[0]) + 6) *
                (sizeof(border) + sizeof(REPLY_PREFIX)) <= REPLY_BYTES,
                "Reserve enough space for the entire help menu");
  replyLine(output, REPLY_QUERY, "%s", border);
  replyLine(output, REPLY_QUERY, "| MediBrick Temperature Firmware %-48s |", FIRMWARE_VERSION);
  replyLine(output, REPLY_QUERY, "%s", border);
  for (const auto& row : rows) replyLine(output, REPLY_QUERY, "%s", row);
  replyLine(output, REPLY_QUERY, "%s", border);
  replyLine(output, REPLY_QUERY, "ADC input ranges: g0 %s, g1 %s, g2 %s, g3 %s.",
        ATTEN_TABLE[0].range, ATTEN_TABLE[1].range, ATTEN_TABLE[2].range, ATTEN_TABLE[3].range);
  replyLine(output, REPLY_QUERY, "Save settings with Ps to restore them at boot.");
}

// Parse up to n numbers separated by commas/spaces, returns the number parsed
int parseNumbers(const char* p, double* out, int n) {
  int count = 0;
  while (count < n) {
    while (*p == ' ' || *p == ',' || *p == '\t') p++;
    if (*p == '\0') break;
    char* end;
    double v = strtod(p, &end);
    if (end == p || !isfinite(v)) return -1;
    out[count++] = v;
    p = end;
  }
  while (*p == ' ' || *p == '\t') p++;
  return (*p == '\0') ? count : -1;   // trailing garbage is an error
}

bool parseIntegerInRange(const char* text, double& value, double minimum, double maximum) {
  return parseNumbers(text, &value, 1) == 1 && value >= minimum && value <= maximum && floor(value) == value;
}

void handleGeneralCommand(char c, Print& output, CommandSource source) {
  switch (c) {
    case '?': helpMenu(output); break;
    case 'H': printTelemetryHeaders(output); break;
    case 's': printSettingsHeader(output); break;
    case 'i': printSystemInfo(output); break;
    case 'T': printTemperatureQuery(output, false); break;
    case 'm': replyLine(output, REPLY_QUERY, "m%u: %s | %s", settings.mode, modeName(settings.mode),
                    measurement_running ? "running" : "stopped"); break;
    case 'A': replyLine(output, REPLY_QUERY, "A%u: autostart %s", settings.autostart, settings.autostart ? "on" : "off"); break;
    case 'l': replyLine(output, REPLY_QUERY, "l%u: logger level", settings.log_level); break;
    case 'z': {   // toggle data display
      if (settings.data_out == 0) {
        replyLine(output, LOG_LEVEL_ERROR, "Select a telemetry link with zS, zB or zA");
        break;
      }
      setDataReporting(!data_reporting);
      printDataOutputSettings(output, LOG_LEVEL_INFO);
      break;
    }
    case '.':
    case '>':
      if (measurement_running && c == '.') {
        stopMeasurement();
        replyLine(output, LOG_LEVEL_INFO, "Stopped");
      } else if (measurement_running) replyLine(output, LOG_LEVEL_INFO, "Already running");
      else if (startMeasurement()) replyLine(output, LOG_LEVEL_INFO, "Started");
      else {
        const auto& adc_driver = TemperatureAdc::driverDiagnostics();
        if (adc_driver.fault_active) {
          replyLine(output, LOG_LEVEL_ERROR, "ADC %s failed (%s %d)", adc_driver.operation,
                    adc_driver.error.status, adc_driver.error.code);
        } else replyLine(output, LOG_LEVEL_ERROR, "Start failed, ADC configuration error");
      }
      break;
    case '<':
      if (measurement_running) { stopMeasurement(); replyLine(output, LOG_LEVEL_INFO, "Stopped"); }
      else                     replyLine(output, LOG_LEVEL_INFO, "Already stopped");
      break;
    case 'x':
      replyLine(output, LOG_LEVEL_INFO, "Rebooting");
      scheduleAction(CommandAction::Reboot, source);
      break;
    default:  replyLine(output, LOG_LEVEL_ERROR, "Unknown command '%c', ? for help", c); break;
  }
}

void handleParameterCommand(const char* cmd, CommandReply& output, CommandSource source);
void handleParameterCommand(const char* cmd, CommandReply& output, CommandSource source) {
  const char* arg = cmd + 1;
  double v[4];
  Settings next = settings;   // candidate for settings that need checking against the limits

  switch (cmd[0]) {
    case 'O': {
      if (strcmp(cmd, "Oc") == 0) {
        if (applied_oled_contrast >= 0) replyLine(output, REPLY_QUERY, "Oc%u selected, %d applied", settings.oled_contrast, applied_oled_contrast);
        else replyLine(output, REPLY_QUERY, "Oc%u selected, active contrast unavailable", settings.oled_contrast);
      } else if (cmd[1] != 'c' || !parseIntegerInRange(cmd + 2, v[0], 0, 255)) {
        replyLine(output, LOG_LEVEL_ERROR, "Usage: Oc or Oc<0..255>");
      } else if (!setOledContrast(static_cast<uint8_t>(v[0]))) {
        replyLine(output, LOG_LEVEL_ERROR, "%s", last_failure);
      } else {
        settings.oled_contrast = static_cast<uint8_t>(v[0]);
        replyLine(output, LOG_LEVEL_INFO, "Oc%u %s. Save with Ps.", settings.oled_contrast,
                  display_available ? "applied" : "selected for OLED startup");
      }
      break;
    }
    case 'T':
      if (strcmp(cmd, "Ts") == 0) printTemperatureQuery(output, true);
      else replyLine(output, LOG_LEVEL_ERROR, "Usage: T or Ts");
      break;
    case 'm': {
      if (arg[0] < '0' || arg[0] > '4' || arg[1] != '\0') {
        replyLine(output, LOG_LEVEL_ERROR, "Usage: m0 (stop), m1 (Ohm), m2 (C), m3 (bridge difference mV), m4 (ADC inputs mV)");
        return;
      }
      const uint8_t mode = arg[0] - '0';
      if (mode == MODE_STOP) {
        stopMeasurement();
        replyLine(output, LOG_LEVEL_INFO, "Stopped; selected mode is m%u", settings.mode);
        break;
      }
      if ((settings.mode == MODE_HALF_BRIDGE) != (mode == MODE_HALF_BRIDGE)) {
        next.mode = mode;
        if (!applySettings(output, next, false)) break;
      } else if (mode != settings.mode) {
        settings.mode = mode;
        last_value_count = 0;
      }
      replyLine(output, LOG_LEVEL_INFO, "Output: %s", modeName(settings.mode));
      break;
    }
    case 'A':
      if ((arg[0] != '0' && arg[0] != '1') || arg[1] != '\0') { replyLine(output, LOG_LEVEL_ERROR, "Usage: A, A0 or A1"); return; }
      settings.autostart = arg[0] - '0';
      replyLine(output, LOG_LEVEL_INFO, "Autostart %s; save with Ps", settings.autostart ? "on" : "off");
      break;
    case 'c': {
      if (parseNumbers(arg, v, 1) != 1 || (v[0] != 2 && v[0] != 4 && v[0] != 6)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: c2, c4 or c6 (ADC channels, 2 per thermistor)"); return; }
      next.channels = (uint8_t)v[0];
      if (applySettings(output, next)) { replyLine(output, LOG_LEVEL_INFO, "ADC channels %u (%u thermistors)", settings.channels, settings.channels / 2); printLimits(output, LOG_LEVEL_INFO, settings); }
      break;
    }
    case 'w': {
      if (parseNumbers(arg, v, 1) != 1 || (v[0] != 0 && v[0] != 1)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: w0 (I2C off) or w1 (I2C on)"); return; }
      next.i2c = (v[0] == 1);
      if (applySettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "I2C %s", settings.i2c ? "on" : "off");
      break;
    }
    case 'f': {
      if (!parseIntegerInRange(arg, v[0], 1, 65535)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: f<Hz>"); return; }
      next.out_rate = (uint16_t)v[0];
      if (applySettings(output, next)) { replyLine(output, LOG_LEVEL_INFO, "Output rate %u Hz, bin size %u, ADC rate %lu Hz", settings.out_rate, settings.bin_size, (unsigned long)settings.channels * settings.out_rate * settings.bin_size); printLimits(output, LOG_LEVEL_INFO, settings); }
      break;
    }
    case 'n': {
      if (!parseIntegerInRange(arg, v[0], 1, 65535)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: n<bin>"); return; }
      next.bin_size = (uint16_t)v[0];
      if (applySettings(output, next, false)) replyLine(output, LOG_LEVEL_INFO, "Bin size %u, ADC rate %lu Hz", settings.bin_size, (unsigned long)settings.channels * settings.out_rate * settings.bin_size);
      break;
    }
    case 'z': {   // data output links
      uint8_t mask = settings.data_out;
      bool report = data_reporting;
      if (cmd[2] != '\0') { replyLine(output, LOG_LEVEL_ERROR, "Data reporting commands must be exactly two characters"); return; }
      switch (cmd[1]) {
        case 's': mask &= (uint8_t)~DATA_OUT_USB; break;                 // USB off
        case 'b': mask &= (uint8_t)~DATA_OUT_BLE; break;                 // BLE off
        case 'a': mask = 0; break;                                       // all off
        case 'S': mask |= DATA_OUT_USB; report = true; break;            // USB on
        case 'B': mask |= DATA_OUT_BLE; report = true; break;            // BLE on
        case 'A': mask = DATA_OUT_ALL;  report = true; break;            // both on
        default:  replyLine(output, LOG_LEVEL_ERROR, "Unknown data reporting command, z[s|b|a] switch off, z[S|B|A] switch on USB, BLE, all"); return;
      }
      if (mask == 0) report = false;
      const uint8_t changed_links = settings.data_out ^ mask;
      if (changed_links & DATA_OUT_USB) usb_rows_until_telemetry = 0;
      if (changed_links & DATA_OUT_BLE) ble_rows_until_telemetry = 0;
      settings.data_out = mask;
      setDataReporting(report);
      printDataOutputSettings(output, LOG_LEVEL_INFO);
      break;
    }
    case 'L': {
      if (strcmp(cmd, "Lq") == 0) {
        printAdcWaitStatus(output);
        break;
      }
      if (cmd[1] == 'q') {
        if (strcmp(cmd, "Lq1") == 0) adc_wait_enabled = true;
        else if (strcmp(cmd, "Lq0") == 0) adc_wait_enabled = false;
        else if (strcmp(cmd, "Lqd") == 0) adc_wait_enabled = ADC_WAIT_DEFAULT_ENABLED;
        else {
          replyLine(output, LOG_LEVEL_ERROR, "Usage: Lq, Lq0 (poll), Lq1 (wait), Lqd (boot default)");
          break;
        }
        replyLine(output, LOG_LEVEL_INFO, "ADC foreground wait %s until reboot", adc_wait_enabled ? "enabled" : "disabled");
        break;
      }
      if (strcmp(cmd, "Li") == 0 || strcmp(cmd, "LI") == 0) {
        const bool fast = cmd[1] == 'I';
        const uint32_t hz = fast ? PANEL_I2C_FAST_HZ : PANEL_I2C_STANDARD_HZ;
        if (i2c_started && !setPanelClock(hz)) {
          replyLine(output, LOG_LEVEL_ERROR, "%s", last_failure);
          break;
        }
        settings.i2c_fast = fast;
        replyLine(output, LOG_LEVEL_INFO, "I2C clock %lu kHz %s. Save with Ps.",
                  (unsigned long)(hz / 1000), i2c_started ? "applied" : "selected for panel startup");
        break;
      }
      const bool usb = cmd[1] == 's';
      const bool ble_link = cmd[1] == 'b';
      if ((usb || ble_link) && cmd[2] == 'a') {
        uint8_t& factor = usb ? settings.usb_decimation : settings.ble_decimation;
        uint8_t& until_next = usb ? usb_rows_until_telemetry : ble_rows_until_telemetry;
        if (cmd[3] == '\0') {
          replyLine(output, REPLY_QUERY, "L%ca%u", cmd[1], factor);
        } else if (!parseIntegerInRange(cmd + 3, v[0], 1, 255)) {
          replyLine(output, LOG_LEVEL_ERROR, "Usage: L%ca or L%ca<1..255>", cmd[1], cmd[1]);
        } else {
          factor = static_cast<uint8_t>(v[0]);
          until_next = 0;
          replyLine(output, LOG_LEVEL_INFO, "L%ca%u. Save with Ps.", cmd[1], factor);
        }
        break;
      }
      if ((usb || ble_link) && cmd[2] == 'u') {
        uint32_t& estimate = usb ? settings.usb_bps : settings.ble_bps;
        if (cmd[3] == '\0') {
          replyLine(output, REPLY_QUERY, "L%cu: %lu bytes/s estimated usable payload", cmd[1], (unsigned long)estimate);
        } else if (!parseIntegerInRange(cmd + 3, v[0], 500, 4000000)) {
          replyLine(output, LOG_LEVEL_ERROR, "Usage: L%cu or L%cu<500..4000000 bytes/s>", cmd[1], cmd[1]);
        } else {
          estimate = static_cast<uint32_t>(v[0]);
          replyLine(output, LOG_LEVEL_INFO, "L%cu%lu bytes/s. Save with Ps.", cmd[1], (unsigned long)estimate);
        }
        break;
      }
      if ((usb || ble_link) && cmd[2] == 'r' && cmd[3] == '\0') {
        const uint8_t factor = usb ? settings.usb_decimation : settings.ble_decimation;
        replyLine(output, REPLY_QUERY, "L%cr: %.2f nominal rows/s (L%ca%u)", cmd[1],
                  (double)settings.out_rate / factor, cmd[1], factor);
        break;
      }
      if ((usb || ble_link) && cmd[2] == 's' && cmd[3] == '\0') {
        printLinkStatus(output, usb);
        if (ble_link && ble_on) output.printBleStats(ble);
        break;
      }
      if (cmd[1] == 's') {   // serial baud rate, applied at next boot
        if (!parseIntegerInRange(cmd + 2, v[0], 9600, 2000000)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Ls<baud>, 9600..2000000"); return; }
        settings.serial_baud = (uint32_t)v[0];
        replyLine(output, LOG_LEVEL_INFO, "Serial baud rate %lu, save with Ps and reboot with x to apply, then reconnect the terminal at the new rate", (unsigned long)settings.serial_baud);
        break;
      }
      if (ble_link && cmd[2] == 'n') {   // BLE name, applied at the next radio start
        const char* name = cmd + 3;
        while (*name == ' ' || *name == '\t') name++;
        const size_t n = strlen(name);
        if (!isPrintableBleName(name, n)) {
          replyLine(output, LOG_LEVEL_ERROR, "Usage: Lbn<name> with printable ASCII characters");
          return;
        }
        strlcpy(settings.ble_name, name, BLE_NAME_LIMIT + 1);
        if (n > BLE_NAME_LIMIT) replyLine(output, LOG_LEVEL_WARN, "BLE name shortened to '%s'", settings.ble_name);
        replyLine(output, LOG_LEVEL_INFO, "BLE name '%s' applies at the next radio start. Save with Ps.", settings.ble_name);
        break;
      }
      if ((cmd[1] == 'b' || cmd[1] == 'B') && cmd[2] == '\0') {   // Lb: BLE stop, LB: BLE start now; the boot default is saved with Ps
        settings.ble_en = (cmd[1] == 'B');
        if (settings.ble_en) {
          if (bleStart()) replyLine(output, LOG_LEVEL_INFO, "BLE enabled as '%s', save with Ps", settings.ble_name);
          else replyLine(output, LOG_LEVEL_ERROR, "BLE start failed");
        } else {
          replyLine(output, LOG_LEVEL_INFO, "BLE stopping, save with Ps to keep it off after reboot");
          scheduleAction(CommandAction::StopBle, source);
        }
        break;
      }
      if (ble_link && cmd[2] == 'm') {   // BLE mode, BLE is restarted if it runs
        if (!parseIntegerInRange(cmd + 3, v[0], 0, 3)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Lbm0 Fast, Lbm1 LowPower, Lbm2 LongRange, Lbm3 Balanced"); return; }
        settings.ble_mode = (uint8_t)v[0];
        const bool restart = ble_on && settings.ble_mode != active_ble_config.mode;
        replyLine(output, LOG_LEVEL_INFO, "BLE mode = %s, %s", bleModeName(settings.ble_mode),
                  restart ? "BLE restarts" : ble_on ? "already active" : "save with Ps");
        if (restart) scheduleAction(CommandAction::RestartBle, source);
        break;
      }
      if (ble_link && cmd[2] == 'p') {   // BLE transmit power
        const bool autoPwr = (cmd[3] == 'd' && cmd[4] == '\0');
        if (!autoPwr && !parseIntegerInRange(cmd + 3, v[0], BLE_PWR_MIN, BLE_PWR_MAX)) {
          replyLine(output, LOG_LEVEL_ERROR, "Usage: Lbp<%d..%d dBm>, Lbpd = default power of the BLE mode", BLE_PWR_MIN, BLE_PWR_MAX); return;
        }
        if (ble_on && !autoPwr && !NimBLEDevice::setPower((int8_t)v[0], PWR_ALL)) {
          replyLine(output, LOG_LEVEL_ERROR, "Failed to apply BLE transmit power");
          return;
        }
        settings.ble_pwr = autoPwr ? (int8_t)BLE_PWR_AUTO : (int8_t)v[0];
        if (autoPwr) replyLine(output, LOG_LEVEL_INFO, "BLE power = default of the mode, %s", ble_on ? "BLE restarts" : "save with Ps");
        else         replyLine(output, LOG_LEVEL_INFO, "BLE power = %d dBm, %s", settings.ble_pwr, ble_on ? "applied now" : "save with Ps");
        if (ble_on && autoPwr) scheduleAction(CommandAction::RestartBle, source);
        else if (ble_on)       active_ble_config.power = settings.ble_pwr;
        break;
      }
      replyLine(output, LOG_LEVEL_ERROR, "Unknown link command '%s', send ? for help", cmd);
      break;
    }
    case 'l': {
      if (!parseIntegerInRange(arg, v[0], LOG_LEVEL_DEBUG, LOG_LEVEL_NONE)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: l<0-5>  0 debug, 1 info, 2 warning, 3 error, 4 critical, 5 none"); return; }
      settings.log_level = (uint8_t)v[0];
      logSetLevel(settings.log_level);
      replyLine(output, LOG_LEVEL_INFO, "Log level %u", settings.log_level);
      break;
    }
    case 'g': {
      if (!parseIntegerInRange(arg, v[0], 0, 3)) {
        replyLine(output, LOG_LEVEL_ERROR, "Usage: g<0-3>  0:%s 1:%s 2:%s 3:%s", ATTEN_TABLE[0].range, ATTEN_TABLE[1].range,
              ATTEN_TABLE[2].range, ATTEN_TABLE[3].range);
        return;
      }
      next.atten = (uint8_t)v[0];
      if (applySettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "Attenuation %u (%s)", settings.atten, ATTEN_TABLE[settings.atten].range);
      break;
    }
    case 'v': {
      if (!parseIntegerInRange(arg, v[0], 1000, 5000)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: v<mV>, 1000..5000"); return; }
      settings.v_in = (int32_t)v[0];
      last_value_count = 0;
      replyLine(output, LOG_LEVEL_INFO, "Vin %ld mV", (long)settings.v_in);
      break;
    }
    case 'r': {
      if (parseNumbers(arg, v, 4) != 4 || v[0] < 1 || v[0] > 3 || floor(v[0]) != v[0] ||
          v[1] < 1 || v[1] > MAX_BRIDGE_RESISTOR || floor(v[1]) != v[1] ||
          v[2] < 1 || v[2] > MAX_BRIDGE_RESISTOR || floor(v[2]) != v[2] ||
          v[3] < 1 || v[3] > MAX_BRIDGE_RESISTOR || floor(v[3]) != v[3]) {
        replyLine(output, LOG_LEVEL_ERROR, "Usage: r<thermistor 1..3>,<R1>,<R2>,<R3> resistors in Ohm"); return;
      }
      const int ch = (int)v[0] - 1;
      settings.r[ch][0] = (int32_t)v[1]; settings.r[ch][1] = (int32_t)v[2]; settings.r[ch][2] = (int32_t)v[3];
      last_value_count = 0;
      replyLine(output, LOG_LEVEL_INFO, "Thermistor %d R1-3: %ld, %ld, %ld Ohm", ch + 1, (long)settings.r[ch][0], (long)settings.r[ch][1], (long)settings.r[ch][2]);
      break;
    }
    case 'h': {
      if (parseNumbers(arg, v, 3) != 3 || v[0] == 0 || v[1] == 0 || v[2] == 0) { replyLine(output, LOG_LEVEL_ERROR, "Usage: h<A>,<B>,<C>, e.g. h1.1e-3,2.37e-4,7.5e-8"); return; }
      float coefficients[3];
      for (int i = 0; i < 3; i++) {
        if (fabs(v[i]) > FLT_MAX) { replyLine(output, LOG_LEVEL_ERROR, "Coefficient out of range"); return; }
        coefficients[i] = (float)v[i];
        if (coefficients[i] == 0.0f) { replyLine(output, LOG_LEVEL_ERROR, "Coefficient must be nonzero"); return; }
      }
      memcpy(settings.sh, coefficients, sizeof(coefficients));
      last_value_count = 0;
      replyLine(output, LOG_LEVEL_INFO, "Steinhart-Hart A=%.10e B=%.10e C=%.10e", settings.sh[0], settings.sh[1], settings.sh[2]);
      break;
    }
    case 'P': {
      if (cmd[1] == 's' && cmd[2] == '\0') {
        if (saveSettings()) replyLine(output, LOG_LEVEL_INFO, "Settings saved");
        else replyLine(output, LOG_LEVEL_ERROR, "Saving settings failed");
      } else if (cmd[1] == 'l' && cmd[2] == '\0') {
        Settings loaded;
        bool ble_name_shortened;
        const ProfileSource profile_source = readSettings(loaded, ble_name_shortened);
        if (profile_source == ProfileSource::Defaults) { replyLine(output, LOG_LEVEL_ERROR, "No saved settings found"); return; }
        if (profile_source == ProfileSource::Invalid) {
          last_profile_result = last_failure = "Saved settings failed validation";
          replyLine(output, LOG_LEVEL_ERROR, "%s", last_failure);
          return;
        }
        requestProfile(output, source, loaded, false, ble_name_shortened);
      } else if (cmd[1] == 'd' && cmd[2] == '\0') {
        Settings stored; setDefaults(stored);
        bool ble_name_shortened;
        const ProfileSource source = readSettings(stored, ble_name_shortened);
        if (source == ProfileSource::Defaults) { replyLine(output, REPLY_QUERY, "No saved settings found"); return; }
        if (source == ProfileSource::Invalid) { replyLine(output, REPLY_QUERY, "Saved settings failed validation"); return; }
        if (ble_name_shortened) replyLine(output, LOG_LEVEL_WARN, "Saved BLE name shortened to '%s'", stored.ble_name);
        replyLine(output, REPLY_QUERY, "Saved settings:");
        printSettings(output, REPLY_QUERY, stored);
      } else if (cmd[1] == 'c' && cmd[2] == '\0') {
        if (clearSettings()) replyLine(output, LOG_LEVEL_INFO, "Saved settings cleared, defaults apply after reboot");
        else replyLine(output, LOG_LEVEL_ERROR, "Clearing settings failed");
      } else if (cmd[1] == 'r' && cmd[2] == '\0') {
        Settings defaults; setDefaults(defaults);
        requestProfile(output, source, defaults, true, false);
      } else {
        replyLine(output, LOG_LEVEL_ERROR, "Usage: Ps (save), Pl (load), Pd (print saved), Pc (clear saved), Pr (reset to factory defaults)");
      }
      break;
    }
    default:
      replyLine(output, LOG_LEVEL_ERROR, "Unknown command '%s', ? for help", cmd);
      break;
  }
}

void serviceCommands(Stream& stream, LineReader<128>& reader, char* input, OutputQueue& queue, CommandSource source);
void serviceCommands(Stream& stream, LineReader<128>& reader, char* input, OutputQueue& queue, CommandSource source) {
  if (pending_action != CommandAction::None || queue.capacity() - queue.available() < REPLY_BYTES) return;
  const bool from_ble = source == CommandSource::Ble;
  if (from_ble && ble_session_changes.load() != handled_ble_session) return;

  const auto result = reader.pollResult(stream, input, 128, COMMAND_BYTES_PER_PASS);
  if (result == LineReader<128>::Result::Pending ||
      (from_ble && ble_session_changes.load() != handled_ble_session)) return;

  command_reply.clear();
  if (result == LineReader<128>::Result::Rejected) {
    replyLine(command_reply, LOG_LEVEL_ERROR, "Invalid or oversized command. Send ? for help.");
  } else {
    while (*input == ' ' || *input == '\t') ++input;
    size_t length = strlen(input);
    while (length && (input[length - 1] == ' ' || input[length - 1] == '\t')) input[--length] = '\0';
    if (!length) return;
    if (length == 1) handleGeneralCommand(input[0], command_reply, source);
    else handleParameterCommand(input, command_reply, source);
  }
  if (!from_ble || ble_session_changes.load() == handled_ble_session) {
    const size_t before = queue.available();
    command_reply.enqueue(queue);
    if (from_ble && queue.available() > before) ble_reply_through = queue.available();
  }
}

void serialTrigger(uint32_t timeout_ms) {
  if (timeout_ms == 0) return;
  LOGln("Waiting up to %lu ms for terminal input", (unsigned long)timeout_ms);
  const uint32_t started = millis();
  while (!Serial.available() && millis() - started < timeout_ms) {
    diagnostics.drain(usb_out_buff);
    drainUsb();
    delay(1);
  }
  for (int pending = Serial.available(); pending > 0; pending--) Serial.read();
}

/* ============================================================================================================================ */
// Setup
/* ============================================================================================================================ */

/* ============================================================================================================================ */
// Battery, display, button and deep sleep
// Battery gauge and OLED are on the I2C bus, they are only used while I2C is on (w1).
/* ============================================================================================================================ */

DriverError readGaugeRegister(uint8_t reg, uint16_t& value) {
  Wire.beginTransmission(MAX1704x_ADDRESS);
  const size_t written = Wire.write(reg);
  const uint8_t status = Wire.endTransmission(written != 1);
  if (status != 0) return {"Wire status", status};
  if (written != 1) return {"bytes queued", static_cast<int>(written)};
  const size_t received = Wire.requestFrom(MAX1704x_ADDRESS, 2);
  if (received != 2) return {"bytes received", static_cast<int>(received)};
  value = (uint16_t(Wire.read()) << 8) | uint8_t(Wire.read());
  return {};
}

DriverError writeGaugeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(MAX1704x_ADDRESS);
  const uint8_t data[] = {reg, uint8_t(value >> 8), uint8_t(value)};
  const size_t written = Wire.write(data, sizeof(data));
  const uint8_t status = Wire.endTransmission();
  if (status != 0) return {"Wire status", status};
  if (written != sizeof(data)) return {"bytes queued", static_cast<int>(written)};
  return {};
}

void markGaugeUnavailable(uint32_t now_us, const char* operation, DriverError error) {
  const bool fault = battery_available || gauge_startup != GaugeStartup::Probe;
  gauge_driver.fail("MAX17048", operation, error, fault ? LOG_LEVEL_WARN : LOG_LEVEL_INFO);
  if (fault) last_failure = "MAX17048 unavailable";
  battery_available = false;
  battery_sample_current = false;
  battery_read_phase = 0;
  battery_empty_timing = false;
  gauge_startup = GaugeStartup::Probe;
  last_gauge_attempt_us = now_us;
  if (display_mode != DISPLAY_DATA) display_update_requested = true;
}

void markGaugeReady(uint32_t now_us) {
  if (!gauge_driver.fault_active) LOGI("MAX17048 initialized and awake");
  battery_available = true;
  last_battery_us = now_us - BATTERY_UPDATE_INTERVAL_US + GAUGE_SETTLE_US;
}

// One checked Wire exchange per pass, including the MAX17048 wake sequence.
bool serviceGaugeStartup(uint32_t now_us) {
  if (battery_available) return false;
  uint16_t value;
  switch (gauge_startup) {
    case GaugeStartup::Probe: {
      if (now_us - last_gauge_attempt_us < PANEL_RETRY_US) return false;
      const DriverError error = readGaugeRegister(MAX17043_VERSION, value);
      if (error) markGaugeUnavailable(now_us, "read version", error);
      else if ((value & 0xFFF0) != 0x0010) markGaugeUnavailable(now_us, "probe", {"unexpected version", value});
      else gauge_startup = GaugeStartup::ReadConfig;
      break;
    }
    case GaugeStartup::ReadConfig: {
      const DriverError error = readGaugeRegister(MAX17043_CONFIG, value);
      if (error) markGaugeUnavailable(now_us, "read config", error);
      else if (value & MAX17043_CONFIG_SLEEP) {
        gauge_awake_config = value & ~MAX17043_CONFIG_SLEEP;
        gauge_needs_mode_clear = true;
        gauge_startup = GaugeStartup::ClearSleep;
      } else if (gauge_needs_mode_clear) gauge_startup = GaugeStartup::ClearEnSleep;
      else gauge_startup = GaugeStartup::DisableHibernate;
      break;
    }
    case GaugeStartup::ClearSleep: {
      const DriverError error = writeGaugeRegister(MAX17043_CONFIG, gauge_awake_config);
      if (error) markGaugeUnavailable(now_us, "clear sleep", error);
      else gauge_startup = GaugeStartup::ClearEnSleep;
      break;
    }
    case GaugeStartup::ClearEnSleep: {
      const DriverError error = writeGaugeRegister(MAX17043_MODE, 0);
      if (error) markGaugeUnavailable(now_us, "clear sleep enable", error);
      else {
        gauge_needs_mode_clear = false;
        gauge_startup = GaugeStartup::VerifyAwake;
      }
      break;
    }
    case GaugeStartup::VerifyAwake: {
      const DriverError error = readGaugeRegister(MAX17043_CONFIG, value);
      if (error) markGaugeUnavailable(now_us, "verify wake", error);
      else if (value & MAX17043_CONFIG_SLEEP) markGaugeUnavailable(now_us, "verify wake", {"sleep bit still set", value});
      else gauge_startup = GaugeStartup::DisableHibernate;
      break;
    }
    case GaugeStartup::DisableHibernate: {
      // The active gauge updates VCELL every 250 ms. Hibernate can take 45 s.
      const DriverError error = writeGaugeRegister(MAX17048_HIBRT, MAX17048_HIBRT_DISHIB);
      if (error) markGaugeUnavailable(now_us, "disable hibernate", error);
      else markGaugeReady(now_us);
      break;
    }
  }
  return true;
}

DriverError writeOled(uint8_t control, const uint8_t* bytes, size_t length) {
  Wire.beginTransmission(SCREEN_ADDRESS);
  size_t written = Wire.write(control);
  if (written == 1) written += Wire.write(bytes, length);
  const uint8_t status = Wire.endTransmission();
  if (status != 0) return {"Wire status", status};
  if (written != length + 1) return {"bytes queued", static_cast<int>(written)};
  return {};
}

void markOledUnavailable(const char* reason, const char* operation, DriverError error) {
  oled_driver.fail("SSD1306", operation, error, reason ? LOG_LEVEL_WARN : LOG_LEVEL_INFO);
  if (reason) last_failure = reason;
  display_available = false;
  applied_oled_contrast = -1;
  oled_needs_enable = false;
  oled_frame_known = false;
  oled_offset = OLED_FRAME_BYTES;
  last_oled_attempt_us = micros();
}

// The 128x32, internal-charge-pump initialization uses the same settings as
// Adafruit_SSD1306::begin(), split into checked command groups. Drawing still
// uses the library framebuffer, and each startup pass gets one Wire write.
bool serviceOledStartup(uint32_t now_us) {
  if (display_available) return false;
  if (!oled_needs_enable) {
    if (now_us - last_oled_attempt_us < PANEL_RETRY_US) return false;
    const uint8_t setup[] = {
      SSD1306_DISPLAYOFF, SSD1306_SETDISPLAYCLOCKDIV, 0x80,
      SSD1306_SETMULTIPLEX, SCREEN_HEIGHT - 1, SSD1306_SETDISPLAYOFFSET, 0,
      SSD1306_SETSTARTLINE, SSD1306_CHARGEPUMP, 0x14, SSD1306_MEMORYMODE, 0,
      SSD1306_SEGREMAP | 1, SSD1306_COMSCANDEC, SSD1306_SETCOMPINS, 0x02,
      SSD1306_SETPRECHARGE, 0xF1, SSD1306_SETVCOMDETECT, 0x40
    };
    const DriverError error = writeOled(0x00, setup, sizeof(setup));
    if (error) markOledUnavailable(nullptr, "write setup", error);
    else if (!display.allocateFrame()) {
      markOledUnavailable("OLED framebuffer allocation failed", "allocate framebuffer",
                          {esp_err_to_name(ESP_ERR_NO_MEM), ESP_ERR_NO_MEM});
    }
    else oled_needs_enable = true;
    return true;
  }

  const uint8_t enable[] = {SSD1306_SETCONTRAST, settings.oled_contrast, SSD1306_DISPLAYALLON_RESUME,
                            SSD1306_NORMALDISPLAY, SSD1306_DEACTIVATE_SCROLL, SSD1306_DISPLAYON};
  const DriverError error = writeOled(0x00, enable, sizeof(enable));
  if (error) {
    markOledUnavailable("OLED startup command failed", "enable display", error);
    return true;
  }
  display_available = true;
  applied_oled_contrast = settings.oled_contrast;
  oled_needs_enable = false;
  last_oled_attempt_us = micros();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);
  display_update_requested = true;
  if (!oled_driver.fault_active) LOGI("SSD1306 initialized");
  return true;
}

bool setOledContrast(uint8_t contrast) {
  if (!display_available || applied_oled_contrast == contrast) return true;
  const uint8_t command[] = {SSD1306_SETCONTRAST, contrast};
  const DriverError error = writeOled(0x00, command, sizeof(command));
  if (error) {
    markOledUnavailable("OLED contrast write failed", "write contrast", error);
    return false;
  }
  applied_oled_contrast = contrast;
  return true;
}

bool setPanelClock(uint32_t hz) {
  const uint32_t previous_hz = Wire.getClock();
  if (previous_hz != hz && !Wire.setClock(hz)) {
    const bool restored = previous_hz && Wire.setClock(previous_hz);
    last_failure = restored ? "I2C clock change failed; previous clock restored" :
                              "I2C clock change failed; previous clock could not be confirmed";
    i2c_driver.fail("I2C", "set clock", {"Wire.setClock result", 0});
    return false;
  }
  i2c_driver.recover("I2C");
  return true;
}

void sendOledChunk() {
  if (oled_offset == OLED_FRAME_BYTES) return;
  const uint8_t* data = display.getBuffer() + oled_offset;
  const uint8_t column = oled_offset % SCREEN_WIDTH;
  const uint8_t page = oled_offset / SCREEN_WIDTH;
  const size_t length = min(OLED_CHUNK_BYTES, size_t(SCREEN_WIDTH - column));
  if (!oled_frame_known || memcmp(oled_last_frame + oled_offset, data, length) != 0) {
    const uint8_t address[] = {SSD1306_PAGEADDR, page, page, SSD1306_COLUMNADDR, column, uint8_t(column + length - 1)};
    const int64_t started_us = esp_timer_get_time();
    const DriverError address_error = writeOled(0x00, address, sizeof(address));
    const DriverError error = address_error ? address_error : writeOled(0x40, data, length);
    max_oled_transfer_us = std::max(max_oled_transfer_us, esp_timer_get_time() - started_us);
    if (error) {
      markOledUnavailable("OLED frame transfer failed", address_error ? "set frame address" : "write frame data", error);
      return;
    }
    last_oled_attempt_us = micros();
    memcpy(oled_last_frame + oled_offset, data, length);
  }
  oled_offset += length;
  if (oled_offset == OLED_FRAME_BYTES) {
    oled_frame_known = true;
    oled_driver.recover("SSD1306");
  }
}

bool serviceOledPresence(uint32_t now_us) {
  if (!display_available || now_us - last_oled_attempt_us < PANEL_RETRY_US) return false;
  last_oled_attempt_us = now_us;
  Wire.beginTransmission(SCREEN_ADDRESS);
  const uint8_t status = Wire.endTransmission();
  if (status != 0) markOledUnavailable("OLED presence check failed", "check presence", {"Wire status", status});
  return true;
}

void clearBatterySample() {
  cell_percent = cell_voltage = charge_rate_percent_per_hour = NAN;
  last_battery_sample_us = 0;
  battery_sample_current = false;
  battery_empty_timing = false;
}

// Start Wire, battery gauge and display
bool startI2c() {
#ifdef I2C_POWER
  gpio_hold_dis((gpio_num_t)I2C_POWER);
  pinMode(I2C_POWER, OUTPUT);
  digitalWrite(I2C_POWER, HIGH);
  delay(10);
#endif
  const uint32_t hz = panelClockHz(settings);
  if (!Wire.begin(-1, -1, hz)) {
    last_failure = "Panel I2C start failed";
    i2c_driver.fail("I2C", "start", {"Wire.begin result", 0}, LOG_LEVEL_ERROR);
    return false;
  }
  Wire.setTimeOut(PANEL_I2C_TIMEOUT_MS);
  i2c_started = true;
  if (!setPanelClock(hz)) return false;

  const uint32_t now_us = micros();
  lipo.setWirePort(Wire);  // Retain the library's sleep command for shutdown.
  clearBatterySample();
  battery_available = false;
  battery_read_phase = 0;
  battery_low_logged = false;
  gauge_startup = GaugeStartup::Probe;
  gauge_needs_mode_clear = false;
  last_gauge_attempt_us = now_us - PANEL_RETRY_US;
  display_available = false;
  applied_oled_contrast = -1;
  oled_needs_enable = false;
  oled_frame_known = false;
  oled_offset = OLED_FRAME_BYTES;
  last_oled_attempt_us = now_us - PANEL_RETRY_US;
  return true;
}

// Stop battery gauge and display, release the I2C pins
bool stopI2c() {
  if (display_available) {
    const uint8_t off = SSD1306_DISPLAYOFF;
    const DriverError error = writeOled(0x00, &off, 1);
    if (error) {
      last_failure = "OLED power-off command failed";
      oled_driver.fail("SSD1306", "turn off display", error);
    }
  }
  display_available = false;
  applied_oled_contrast = -1;
  battery_available = false;
  clearBatterySample();
  oled_offset = OLED_FRAME_BYTES;
  if (i2c_started) {
    if (!Wire.end()) {
      last_failure = "Panel I2C stop failed";
      i2c_driver.fail("I2C", "stop", {"Wire.end result", 0}, LOG_LEVEL_ERROR);
      return false;
    }
    i2c_started = false;
  }
  return true;
}

bool syncI2c() {
  if (!settings.i2c) return !i2c_started || stopI2c();
  if (!i2c_started) return startI2c();
  return setPanelClock(panelClockHz(settings)) && setOledContrast(settings.oled_contrast);
}

// Output value of one sample for the display, same conversion as the data lines
float displayValue(int16_t raw, int ch) {
  if (settings.mode == MODE_HALF_BRIDGE || settings.mode == MODE_VOLTAGE) return (float)raw;
  const int32_t R = calcres(raw, settings.v_in, settings.r[ch][0], settings.r[ch][1], settings.r[ch][2]);
  if (settings.mode == MODE_RESISTANCE) return (float)R;
  return calctemp(R, settings.sh[0], settings.sh[1], settings.sh[2]);
}

void drawBatteryIndicator(int x, int y, float percent) {
  display.drawBitmap(x, y, BATTERY_BITMAP, BAT_W, BAT_H, SSD1306_WHITE);
  float pct = isfinite(percent) ? percent : 0.0f;
  if (pct < 0.0f) pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  int width = (int)roundf((pct / 100.0f) * BAT_FULL);
  display.fillRect(x + 3, y + 3, width, BAT_THICK, SSD1306_WHITE);
}

// Two boxes, discharge fills the left one, charge the right one, scaled to +-max_percent per hour
void drawChargingIndicator(int x, int y, int width, int height, float percent_per_hour, float max_percent) {
  display.drawRect(x, y, width, height, SSD1306_WHITE);
  display.drawRect(x + width + 1, y, width, height, SSD1306_WHITE);
  const float rate = isfinite(percent_per_hour) ? percent_per_hour : 0.0f;
  int inner = (int)roundf((width - 2) * (fabsf(rate) / max_percent));
  if (inner > width - 2) inner = width - 2;
  if (inner == 0 && fabsf(rate) > 0.05f) inner = 1;   // small rates stay visible
  if (rate < 0.0f) display.fillRect(x + width - inner, y + 2, inner, height - 4, SSD1306_WHITE);
  else             display.fillRect(x + width + 2, y + 2, inner, height - 4, SSD1306_WHITE);
}

void drawStatusScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  switch (boot_report.wake_reason) {
    case ESP_SLEEP_WAKEUP_UNDEFINED: display.print("Boot status"); break;
    case ESP_SLEEP_WAKEUP_EXT0:
    case ESP_SLEEP_WAKEUP_GPIO:      display.print("Wake: button"); break;
    default:
      display.print("Wake cause: ");
      display.print(static_cast<int>(boot_report.wake_reason));
      break;
  }

  display.setCursor(0, 8);
  display.print("ADC: ");
  if (TemperatureAdc::driverDiagnostics().fault_active) display.print("fault");
  else if (measurement_running) {
    display.print(last_value_count ? "running m" : "waiting m");
    display.print(settings.mode);
  } else display.print("stopped");

  display.setCursor(0, 16);
  display.print("BLE: ");
  if (!ble_on) display.print(settings.ble_en ? "unavailable" : "off");
  else if (ble.isSubscribed()) display.print("subscribed");
  else display.print(ble.isConnected() ? "connected" : "advertising");

  display.setCursor(0, 24);
  switch (batterySampleState(micros())) {
    case BatterySampleState::Missing: display.print("Gauge: missing"); break;
    case BatterySampleState::Stale:   display.print("Gauge: stale"); break;
    case BatterySampleState::Fresh:
      if (cell_voltage <= 2.5f) display.print("Battery: absent");
      else {
        display.print("Battery: ");
        display.print(cell_percent, 0);
        display.print("%");
      }
      break;
  }
}

void drawBatteryScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  const auto state = batterySampleState(micros());
  if (state != BatterySampleState::Fresh || cell_voltage <= 2.5f) {
    display.setCursor(0, 0);
    display.print(state == BatterySampleState::Stale ? "Gauge stale" :
                  state == BatterySampleState::Missing ? "Gauge missing" : "No battery");
    return;
  }
  drawBatteryIndicator(BAT_X, BAT_Y, cell_percent);
  drawChargingIndicator(CHRG_X, CHRG_Y, BAT_W / 2, BAT_H - 2, charge_rate_percent_per_hour, 10.0f);
  display.setCursor(BAT_X + BAT_W + 4, CHRG_Y + 3);
  if (isfinite(charge_rate_percent_per_hour)) { display.print(charge_rate_percent_per_hour, 1); display.print("%/hr"); }
  else                                        { display.print("rate n/a"); }
  display.setCursor(BAT_X + BAT_W + 4, BAT_Y + 4);
  if (isfinite(cell_percent)) { display.print(cell_percent, 0); display.print("%"); }
  else                        { display.print("bat n/a"); }
}

// Run state and unit in the top row, then the latest value of every thermistor (3 rows, a second column for more than 3 values)
void drawMeasurementScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(measurement_running ? "Measuring" : "Stopped");
  display.setCursor(70, 0);
  display.print((settings.mode == MODE_HALF_BRIDGE || settings.mode == MODE_VOLTAGE) ? "mV" : (settings.mode == MODE_RESISTANCE) ? "Ohm" : "degC");
  if (batterySampleState(micros()) == BatterySampleState::Fresh && cell_voltage > 2.5f && cell_percent < BATTERY_LOW_PERCENT) {
    display.setCursor(100, 0);
    display.print("LOW");
  }
  const int n = valuesPerLine(settings);
  const bool stale = esp_timer_get_time() - TemperatureAdc::statistics().last_bin_us > cachedBinMaxAgeUs();
  const bool show_degrees = settings.mode == MODE_TEMPERATURE;
  for (int i = 0; i < n && i < 6; i++) {
    display.setCursor((i / 3) * 64, 8 * (1 + i % 3));
    display.print(i + 1);
    display.print(": ");
    const char* state = !measurement_running ? "STOPPED" : i >= last_value_count ? "MISSING" : stale ? "STALE" : nullptr;
    char field[8];
    if (!state) {
      const float value = displayValue(last_bin_raw[i], i);
      if (!isfinite(value) || (settings.mode == MODE_RESISTANCE && value <= 0)) {
        state = "INVALID";
      } else if (show_degrees) {
        if (snprintf(field, sizeof(field), "%7.2f", value) >= int(sizeof(field))) state = "RANGE";
      } else if (snprintf(field, sizeof(field), "%7.0f", value) >= int(sizeof(field))) {
        state = "RANGE";
      }
    }
    if (state) snprintf(field, sizeof(field), "%7s", state);
    display.print(field);
  }
}

bool externalPowerPresent() {
  return USB_POWER_SENSE_PIN >= 0 && digitalRead(USB_POWER_SENSE_PIN) == HIGH;
}

bool validCellVoltage(float voltage) {
  return voltage > 2.5f && voltage <= 4.5f;
}

float readBatteryVoltage() {
  uint16_t raw;
  if (!battery_available || readGaugeRegister(MAX17043_VCELL, raw)) return NAN;
  const float voltage = raw * 0.000078125f;
  return validCellVoltage(voltage) ? voltage : NAN;
}

bool batteryStartupAllowed() {
  if (externalPowerPresent()) return true;
  if (battery_available) delay(GAUGE_SETTLE_US / 1000);
  const float voltage = readBatteryVoltage();
  if (externalPowerPresent()) return true;
  if (low_battery_wake_lock) return voltage >= BATTERY_RESTART_VOLT;
  return !isfinite(voltage) || voltage > BATTERY_SHUTDOWN_VOLT;
}

bool wakeButtonReleased() {
  return button_state == HIGH && digitalRead(BUTTON_PIN) == HIGH &&
         micros() - last_button_change_us >= BUTTON_DEBOUNCE_US;
}

void enterDeepSleep(const char* reason, bool low_battery) {
  if (pending_action != CommandAction::None) return;
  sleep_low_battery = low_battery;
  scheduleAction(CommandAction::Sleep, CommandSource::Usb);
  if (low_battery) LOGW("%s, preparing deep sleep. Connect USB to charge.", reason);
  else LOGI("%s, preparing deep sleep. Press the button after shutdown to wake up.", reason);
  if (display_available) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print("Sleeping...");
    display.setCursor(0, 8);
    display.print(reason);
    oled_offset = 0;
    oled_frame_known = false; // The notice can replace a partially sent frame.
  }
}

esp_err_t configureButtonWake(int wake_level) {
  const auto pin = (gpio_num_t)BUTTON_PIN;
#if defined(CONFIG_IDF_TARGET_ESP32C5)
  // A falling edge wakes on a new press, even if the pin was low at sleep entry.
  (void)wake_level;
  const esp_err_t error = gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
  if (error != ESP_OK) return error;
  return esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(1ULL << BUTTON_PIN,
                                                           ESP_GPIO_WAKEUP_GPIO_NEGEDGE);
#else
  esp_err_t error = rtc_gpio_init(pin);
  if (error == ESP_OK) error = rtc_gpio_set_direction(pin, RTC_GPIO_MODE_INPUT_ONLY);
  if (error == ESP_OK) error = rtc_gpio_pulldown_dis(pin);
  if (error == ESP_OK) error = rtc_gpio_pullup_en(pin);
  if (error != ESP_OK) return error;
  return esp_sleep_enable_ext0_wakeup(pin, wake_level);
#endif
}

void restoreWakeButton() {
#if defined(CONFIG_IDF_TARGET_ESP32C5)
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
  gpio_wakeup_disable_on_hp_periph_powerdown_sleep((gpio_num_t)BUTTON_PIN);
  gpio_hold_dis((gpio_num_t)BUTTON_PIN);
#else
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
  rtc_gpio_deinit((gpio_num_t)BUTTON_PIN);
#endif
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  button_state = button_raw_state = digitalRead(BUTTON_PIN);
  button_ignore_release = button_state == LOW;
  last_button_change_us = micros();
}

#if defined(ARDUINO_ESP32C5_THING_PLUS)
esp_err_t enablePeripheralPower() {
  // Set up the output before releasing the sleep hold.
  esp_err_t error = gpio_set_level(PERIPHERAL_POWER_PIN, HIGH);
  if (error == ESP_OK) error = gpio_set_direction(PERIPHERAL_POWER_PIN, GPIO_MODE_OUTPUT);
  if (error == ESP_OK) error = gpio_hold_dis(PERIPHERAL_POWER_PIN);
  if (error == ESP_OK) delay(10); // Allow 3.3V_P to settle before starting the panel.
  return error;
}
#endif

esp_err_t tryEnterSleep() {
  // On level-wake targets, let a held button wake a critical shutdown on
  // release. The startup voltage check still runs before starting any loads.
  const int wake_level = sleep_low_battery && digitalRead(BUTTON_PIN) == LOW ? HIGH : LOW;
  esp_err_t error = configureButtonWake(wake_level);
  if (error != ESP_OK) return error;
#if !defined(CONFIG_IDF_TARGET_ESP32C5)
  const auto wake_pin = (gpio_num_t)BUTTON_PIN;
  if (rtc_gpio_get_level(wake_pin) == wake_level) return ESP_ERR_SLEEP_REJECT;
#endif
#ifdef I2C_POWER
  digitalWrite(I2C_POWER, LOW);
  error = gpio_hold_en((gpio_num_t)I2C_POWER);
  if (error != ESP_OK) return error;
#endif
#ifdef NEOPIXEL_POWER
  pinMode(NEOPIXEL_POWER, OUTPUT);
  digitalWrite(NEOPIXEL_POWER, LOW);
  error = gpio_hold_en((gpio_num_t)NEOPIXEL_POWER);
  if (error != ESP_OK) return error;
#endif
#if defined(ARDUINO_ESP32C5_THING_PLUS)
  error = gpio_set_level(PERIPHERAL_POWER_PIN, LOW);
  if (error == ESP_OK) error = gpio_hold_en(PERIPHERAL_POWER_PIN);
  if (error != ESP_OK) return error;
#endif
#if (defined(NEOPIXEL_POWER) || defined(I2C_POWER)) && !SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP
  gpio_deep_sleep_hold_en();
#endif
#if !defined(CONFIG_IDF_TARGET_ESP32C5)
  if (rtc_gpio_get_level(wake_pin) == wake_level) return ESP_ERR_SLEEP_REJECT;
#endif
  if (sleep_low_battery) low_battery_wake_lock = true;
  return esp_deep_sleep_try_to_start();  // Returns only when sleep is rejected.
}

void finishShutdown(bool sleep) {
  if (sleep && sleep_low_battery) {
    const bool external = externalPowerPresent();
    if (external && battery_startup_blocked) {
      ESP.restart();
      return;
    }
    if (external || (!battery_startup_blocked &&
        (batterySampleState(micros()) != BatterySampleState::Fresh || !(readBatteryVoltage() <= BATTERY_SHUTDOWN_VOLT)))) {
      last_failure = external ? "Sleep canceled: external power detected" : "Sleep canceled: low voltage not confirmed";
      LOGW("%s", last_failure);
      display_update_requested = true;
      battery_empty_timing = false;
      sleep_low_battery = false;
      return;
    }
  }
  const bool was_running = measurement_running;
  const bool was_i2c_started = i2c_started;
  const bool was_ble_on = ble_on;
  const BleRadioConfig previous_radio = active_ble_config;
  stopMeasurement();
  if (sleep && battery_available) {
    uint16_t config;
    const int sleep_result = lipo.sleep();
    const DriverError error = sleep_result != 0 ? DriverError{"MAX17048 sleep result", sleep_result}
                                                : readGaugeRegister(MAX17043_CONFIG, config);
    if (error) gauge_driver.fail("MAX17048", "enter sleep", error);
    else if (!(config & MAX17043_CONFIG_SLEEP)) {
      gauge_driver.fail("MAX17048", "verify sleep", {"sleep bit clear", config});
    }
  }
  const bool bus_stopped = stopI2c();
  bleStop();
  if (!sleep) {
    ESP.restart();
    return;
  }
  const esp_err_t error = bus_stopped || sleep_low_battery ? tryEnterSleep() : ESP_ERR_INVALID_STATE;

  restoreWakeButton();
  if (sleep_low_battery) {
    battery_startup_blocked = true;
    LOGW("Low-battery sleep rejected (%s); retrying with loads off", esp_err_to_name(error));
    scheduleAction(CommandAction::Sleep, CommandSource::Usb);
    return;
  }
#if (defined(NEOPIXEL_POWER) || defined(I2C_POWER)) && !SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP
  gpio_deep_sleep_hold_dis();
#endif
#ifdef NEOPIXEL_POWER
  gpio_hold_dis((gpio_num_t)NEOPIXEL_POWER);
  pinMode(NEOPIXEL_POWER, INPUT);
#endif
#ifdef I2C_POWER
  gpio_hold_dis((gpio_num_t)I2C_POWER);
#endif
#if defined(ARDUINO_ESP32C5_THING_PLUS)
  const bool peripheral_power_restored = enablePeripheralPower() == ESP_OK;
#else
  const bool peripheral_power_restored = true;
#endif
  const bool panel_restored = !was_i2c_started || startI2c(); // The foreground resumes optional-device startup.
  const bool adc_restored = !was_running || startMeasurement();
  const bool radio_restored = !was_ble_on || bleStart(previous_radio);
  last_failure = peripheral_power_restored && adc_restored && radio_restored && panel_restored ?
      "Sleep rejected; previous run state restored" : "Sleep rejected; hardware recovery incomplete";
  LOGE("%s (%s)", last_failure, esp_err_to_name(error));
}

// A tap changes the page on release. A long hold starts shutdown while pressed.
void serviceButton(uint32_t now) {
  const int reading = digitalRead(BUTTON_PIN);
  if (reading != button_raw_state) { button_raw_state = reading; last_button_change_us = now; }
  if (now - last_button_change_us < BUTTON_DEBOUNCE_US) return;
  if (button_raw_state != button_state) {
    button_state = button_raw_state;
    if (button_state == LOW) {
      button_pressed_us = last_button_change_us;
    } else {
      if (!button_ignore_release && !shutdownPending() && display_available) {
        switch (display_mode) {
          case DISPLAY_STATUS:  display_mode = DISPLAY_BATTERY; break;
          case DISPLAY_BATTERY: display_mode = DISPLAY_DATA; break;
          case DISPLAY_DATA:    display_mode = DISPLAY_STATUS; break;
        }
        display_update_requested = true;
      }
      button_ignore_release = false;
    }
  }
  if (button_state == LOW && !button_ignore_release && pending_action == CommandAction::None &&
      now - button_pressed_us >= BUTTON_LONG_PRESS_US) {
    button_ignore_release = true;
    enterDeepSleep("Long press", false);
  }
}

// Return true when this pass used the bus for one gauge register.
bool serviceBattery(uint32_t now) {
  if (!battery_available || (!battery_read_phase && (now - last_battery_us) < BATTERY_UPDATE_INTERVAL_US)) return false;
  static constexpr uint8_t registers[] = {MAX17043_VCELL, MAX17043_SOC, MAX17048_CRATE};
  const int64_t started_us = esp_timer_get_time();
  const DriverError error = readGaugeRegister(registers[battery_read_phase], battery_raw[battery_read_phase]);
  max_gauge_read_us = std::max(max_gauge_read_us, esp_timer_get_time() - started_us);
  if (error) {
    static const char* const operations[] = {"read voltage", "read charge", "read charge rate"};
    markGaugeUnavailable(now, operations[battery_read_phase], error);
    return true;
  }
  if (++battery_read_phase < sizeof(registers)) return true;
  battery_read_phase = 0;
  last_battery_us = now;
  if (batterySampleState(now) != BatterySampleState::Fresh) battery_empty_timing = false;
  cell_voltage = battery_raw[0] * 0.000078125f;
  cell_percent = battery_raw[1] / 256.0f;
  charge_rate_percent_per_hour = int16_t(battery_raw[2]) * 0.208f;
  last_battery_sample_us = now;
  battery_sample_current = true;
  gauge_driver.recover("MAX17048");

  const bool battery_present = validCellVoltage(cell_voltage);
  const bool low = battery_present && cell_percent < BATTERY_LOW_PERCENT;
  if (low && !battery_low_logged) LOGW("Low battery: %.0f %%", cell_percent);
  battery_low_logged = low;
  const bool empty = battery_present && cell_voltage <= BATTERY_SHUTDOWN_VOLT;
  if (!empty || externalPowerPresent()) {
    battery_empty_timing = false;
  } else if (!battery_empty_timing) {
    battery_empty_timing = true;
    battery_empty_since_us = now;
    LOGW("Battery %.2f V, shutting down if voltage stays low", cell_voltage);
  } else if (now - battery_empty_since_us >= BATTERY_SHUTDOWN_HOLD_US) {
    enterDeepSleep("Low battery", true);
  }
  return true;
}

uint32_t displayIntervalUs() {
  return display_mode == DISPLAY_DATA ? DISPLAY_DATA_UPDATE_INTERVAL_US : DISPLAY_BATTERY_UPDATE_INTERVAL_US;
}

void serviceBatteryAndDisplay(uint32_t now) {
  if (!i2c_started) return;
  if (!shutdownPending() && (serviceBattery(now) || serviceGaugeStartup(now) || serviceOledStartup(now))) return;
  if (!display_available) { display_update_requested = false; return; }
  if (oled_offset != OLED_FRAME_BYTES) {
    sendOledChunk();
    return;
  }
  if (shutdownPending() || serviceOledPresence(now)) return;
  if (display_update_requested || (now - last_display_us) >= displayIntervalUs()) {
    last_display_us = now;
    display_update_requested = false;
    const int64_t started_us = esp_timer_get_time();
    switch (display_mode) {
      case DISPLAY_STATUS:  drawStatusScreen(); break;
      case DISPLAY_BATTERY: drawBatteryScreen(); break;
      case DISPLAY_DATA:    drawMeasurementScreen(); break;
    }
    max_screen_render_us = std::max(max_screen_render_us, esp_timer_get_time() - started_us);
    oled_offset = 0;
  }
}

// Serial.setTxBufferSize() exists for UART and hardware CDC, not for TinyUSB CDC (ESP32-S3 with USB mode TinyUSB)
#if !(defined(CONFIG_IDF_TARGET_ESP32S3) && defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 0) && ARDUINO_USB_CDC_ON_BOOT)
  #define SERIAL_HAS_TX_BUFFER_SIZE 1
#endif

void setup() {

  // Wake up from deep sleep: release the pins held during sleep
#if !SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP
  gpio_deep_sleep_hold_dis();
#endif
#ifdef I2C_POWER
  gpio_hold_dis((gpio_num_t)I2C_POWER);
#endif
#ifdef NEOPIXEL_POWER
  gpio_hold_dis((gpio_num_t)NEOPIXEL_POWER);
#endif
#if defined(CONFIG_IDF_TARGET_ESP32C5)
  gpio_hold_dis((gpio_num_t)BUTTON_PIN);
#endif
#if defined(ARDUINO_ESP32C5_THING_PLUS)
  if (enablePeripheralPower() != ESP_OK) last_failure = "Peripheral power GPIO setup failed";
#endif
  if (rtc_gpio_is_valid_gpio((gpio_num_t)BUTTON_PIN)) rtc_gpio_deinit((gpio_num_t)BUTTON_PIN);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  if constexpr (USB_POWER_SENSE_PIN >= 0) pinMode(USB_POWER_SENSE_PIN, INPUT);
  button_raw_state = button_state = digitalRead(BUTTON_PIN);
  button_ignore_release = (button_state == LOW);   // still held from the wake up
  last_button_change_us = micros();

  // Serial Interface ------------
#ifdef SERIAL_HAS_TX_BUFFER_SIZE
  Serial.setTxBufferSize(4096);   // must be before begin(), more room for the data between two passes of the main loop
#endif
  Serial.begin(BAUDRATE);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  // Retry short USB writes from the output queue. Waiting inside the USB
  // driver can stall the foreground BLE pump when the monitor is not reading.
  Serial.setTxTimeoutMs(0);
#endif

  // Logging level ---------------
  logSetOutput(diagnostics);
  serialTrigger(SERIAL_TRIGGER_TIMEOUT_MS);

  // Settings -------------------
  setDefaults(settings);
  bool ble_name_shortened;
  boot_report.profile = readSettings(settings, ble_name_shortened);
  boot_report.wake_reason = esp_sleep_get_wakeup_cause();
  if (boot_report.wake_reason != ESP_SLEEP_WAKEUP_UNDEFINED) display_mode = DISPLAY_STATUS;
  boot_report.autostart = settings.autostart;
  boot_report.ble_requested = settings.ble_en;
  logSetLevel(settings.log_level);
  if (ble_name_shortened) LOGW("Saved BLE name shortened to '%s'", settings.ble_name);
#if !defined(ARDUINO_USB_CDC_ON_BOOT) || !ARDUINO_USB_CDC_ON_BOOT   // native USB CDC has no baud rate
  if (settings.serial_baud != BAUDRATE) Serial.updateBaudRate(settings.serial_baud);
#endif
  if (boot_report.profile == ProfileSource::Invalid) {
    last_failure = "Saved profile failed validation";
    LOGW("Saved profile failed validation, using defaults");
  }

  // Check the battery before starting BLE, the OLED, or acquisition. A saved
  // w0 still needs a temporary gauge check to clear a known low-battery wake.
  if ((settings.i2c || (low_battery_wake_lock && !externalPowerPresent())) && startI2c()) {
    for (int step = 0; step < 6 && serviceGaugeStartup(micros()); ++step) {}
  }
  if (!batteryStartupAllowed()) {
    battery_startup_blocked = true;
    enterDeepSleep("Low battery", true);
    return;
  }
  low_battery_wake_lock = false;
  if (!settings.i2c && i2c_started) syncI2c();
  if (settings.i2c && i2c_started) {
    for (int step = 0; step < 2 && serviceOledStartup(micros()); ++step) {}
  }

  // BLE Serial -----------------
  if (settings.ble_en) {
    boot_report.ble_started = bleStart();
    if (!boot_report.ble_started) LOGE("BLE initialization failed");
  } else {
    LOGI("BLE is off (LB starts it)");
  }

  boot_report.gauge_found = battery_available;
  boot_report.display_found = display_available;

  if (settings.autostart) {
    boot_report.adc_started = startMeasurement();
    if (!boot_report.adc_started && !TemperatureAdc::driverDiagnostics().fault_active) LOGE("ADC start failed; use i for status and > to retry");
  }
  LOGI("Send ? for the command menu");
}

/* ============================================================================================================================ */
// Main Loop
/* ============================================================================================================================ */

void processAdcBins(const TemperatureAdc::Batch& batch) {
  if (batch.bins == 0) return;
  const int values = batch.values_per_bin;
  const int16_t* last = batch.samples + (batch.bins - 1) * values;
  last_value_count = min(values, 6);
  memcpy(last_bin_raw, last, last_value_count * sizeof(*last));
  const uint8_t streaming_links = telemetryLinks();
  if (streaming_links) {
    const int16_t* sample_buffer = batch.samples;

    for (size_t i = 0; i < batch.bins; ++i, sample_buffer += values) {
      uint8_t due = 0;
      if ((streaming_links & DATA_OUT_USB) && telemetryRowDue(settings.usb_decimation, usb_rows_until_telemetry)) due |= DATA_OUT_USB;
      if ((streaming_links & DATA_OUT_BLE) && telemetryRowDue(settings.ble_decimation, ble_rows_until_telemetry)) due |= DATA_OUT_BLE;
      if (!due) continue;
      int n = 0;
      const auto append = [&](const char* format, auto... values) {
        if (n < 0 || static_cast<size_t>(n) >= sizeof(out_text_buffer)) return;
        const int written = snprintf(out_text_buffer + n, sizeof(out_text_buffer) - n, format, values...);
        n = written < 0 ? -1 : n + written;
      };
      for (int ch = 0; ch < values; ch++) {
        const char* sep = (ch > 0) ? ", " : "";
        if (settings.mode == MODE_HALF_BRIDGE || settings.mode == MODE_VOLTAGE) {
          append("%s%d", sep, sample_buffer[ch]);
        } else {
          int32_t T_R = calcres(sample_buffer[ch], settings.v_in, settings.r[ch][0], settings.r[ch][1], settings.r[ch][2]); // resistance in Ohm
          if (settings.mode == MODE_RESISTANCE) {
            append("%s%ld", sep, (long)T_R);
          } else {
            const float T = calctemp(T_R, settings.sh[0], settings.sh[1], settings.sh[2]);
            append("%s%5.2f", sep, T);
          }
        }
      }
      append("\r\n");
      if (n > 0 && static_cast<size_t>(n) < sizeof(out_text_buffer)) queueLine(due, out_text_buffer, n);
      else ++formatted_lines_dropped;
    }
  }
}

bool canWaitAfterAdcRead() {
  if (!adcFrameAllowsWait() || pending_action != CommandAction::None || Serial.available() ||
      (Serial && usb_out_buff.available()) || ble_waiting_for_disconnect ||
      ble_session_changes.load() != handled_ble_session) return false;

  const uint32_t now_us = micros();
  if (bleSessionReady()) {
    if (ble.getRxUsed() || ble.getTxUsed()) return false;
    const size_t queued = ble_out_buff.available();
    // Telemetry that is still batching has no send work until it fills or expires.
    if (queued && (!batchBleTelemetry() || !ble_batch_started_us || queued >= BLE_BATCH_BYTES ||
                   now_us - ble_batch_started_us >= BLE_BATCH_MAX_WAIT_US - ADC_WAIT_TICK_US)) return false;
  }
  if (button_raw_state != button_state ||
      (button_state == LOW && !button_ignore_release &&
       now_us - button_pressed_us >= BUTTON_LONG_PRESS_US - ADC_WAIT_TICK_US)) return false;
  if (i2c_started) {
    if (battery_read_phase || (!battery_available && gauge_startup != GaugeStartup::Probe) || oled_needs_enable) return false;
    if (battery_available && now_us - last_battery_us >= BATTERY_UPDATE_INTERVAL_US - ADC_WAIT_TICK_US) return false;
    if (display_available && (oled_offset != OLED_FRAME_BYTES || display_update_requested ||
                              now_us - last_display_us >= displayIntervalUs() - ADC_WAIT_TICK_US)) return false;
  }
  return true;
}

void loop() {
  if (battery_startup_blocked) {
    diagnostics.drain(usb_out_buff);
    drainUsb();
    serviceCommandAction();
    delay(1);
    return;
  }
  // Drain available ADC data before command handlers, formatting, or panel I²C.
  // Consume these bins with the acquisition settings in effect when they were read.
  const auto batch = measurement_running ? TemperatureAdc::readBins() : TemperatureAdc::Batch{};
  refreshUsbSession();
  refreshBleSession();
  processAdcBins(batch);

  if (bleSessionReady()) {
    serviceCommands(ble, ble_lr, ble_input_buff, ble_out_buff, CommandSource::Ble);
  }
  serviceCommands(Serial, serial_lr, serial_input_buff, usb_out_buff, CommandSource::Usb);

  const uint32_t now_us = micros();
  serviceButton(now_us);
  serviceBatteryAndDisplay(now_us);

  // Output ---------------------
  if (pending_action != CommandAction::Reboot) diagnostics.drain(usb_out_buff);
  drainUsb();
  refreshBleSession();
  drainBle();
  if (ble_on && !ble_waiting_for_disconnect && ble_session_changes.load() == handled_ble_session) ble.update();
  serviceCommandAction();

  // BLE watchdog: a client is subscribed, the BLE output buffer is at least half full and no byte went out for BLE_STALL_MS.
  // Close the stalled connection so the client can reconnect.
  static uint32_t ble_progress_ms = 0, ble_last_bytes = 0;
  const uint32_t now_ms = millis();
  sampleSystemResources(now_ms);
  if (pending_action != CommandAction::None || !bleSessionReady() ||
      ble_bytes_sent != ble_last_bytes || ble_out_buff.available() < (OUT_BUFFER_SIZE - REPLY_BYTES) / 2) {
    ble_last_bytes = ble_bytes_sent;
    ble_progress_ms = now_ms;
  } else if (now_ms - ble_progress_ms > BLE_STALL_MS) {
    LOGW("BLE transmit stalled, disconnecting the peer");
    requestBlePeerClose();
    ++ble_stall_disconnects;
    ble_last_bytes = ble_bytes_sent;
    ble_progress_ms = now_ms;
  }

  if (!measurement_running) delay(1);   // idle, give other tasks time
  else if (adc_wait_enabled && batch.bins == 0 && canWaitAfterAdcRead()) {
    ++adc_wait_count;
    vTaskDelay(1);
  } else yield();
}

/* ============================================================================================================================ */
// Thermistor related functions
/* ============================================================================================================================ */

// Calculating the actual resistance of the thermistor based on the measurements
// [Wikipedia Wheatstone bridge formula](https://en.wikipedia.org/wiki/Wheatstone_bridge):
// $ R_{\text{Thermistor}} = \frac{R_3 \left( V_{\text{in}} R_2 - V_{\text{diff}} (R_1 + R_2) \right)}{V_{\text{in}} R_1 + V_{\text{diff}} (R_1 + R_2)} $
int32_t calcres(
  int16_t Vdiff, // Voltage difference between two measurement points in Wheatstone bridge in mV
  int32_t Vin,   // Voltage from power supply for Wheatstone bridge input in mV
  int32_t R1,    // Resistor 1 in Wheatstone bridge in Ohms
  int32_t R2,    // Resistor 2 in Wheatstone bridge in Ohms
  int32_t R3     // Resistor 3 in Wheatstone bridge in Ohms
) {
  // Use signed 64-bit intermediates for bridge products and negative voltage differences.
  int64_t numerator = int64_t(R3) * ( (int64_t(Vin) * R2) + (int64_t(Vdiff) * (R1 + R2)) );
  int64_t denominator = (int64_t(Vin) * R1) - (int64_t(Vdiff) * (R1 + R2));
  if (denominator == 0) return 0;
  const int64_t resistance = numerator / denominator;
  if (resistance < INT32_MIN || resistance > INT32_MAX) return 0;
  return int32_t(resistance);
}

// Calculate the temperature based on measured component values and manufacturer data: https://en.wikipedia.org/wiki/Steinhart%E2%80%93Hart_equation
// Returns degrees Celsius, or NAN for invalid resistance or temperatures outside the calibrated range.
float calctemp(
  int32_t R,     // Resistance in Ohm
  float A,       // Steinhart-Hart Coefficient A
  float B,       // Steinhart-Hart Coefficient B
  float C        // Steinhart-Hart Coefficient C
) {
  if (R <= 0) return NAN;
  const float lnR = logf(float(R));
  const float Tinv = A + (B * lnR) + (C * (lnR * lnR * lnR));
  const float T = 1.0f / Tinv - 273.15f;
  // Calibration is valid between 0 and 50 degrees Celsius.
  return (T >= -50.0f && T <= 150.0f) ? T : NAN;
}
