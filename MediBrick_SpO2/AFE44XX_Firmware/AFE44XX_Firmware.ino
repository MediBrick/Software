/******************************************************************************************************/
// AFE44XX Interactive Program
//
// Allows user to experiment with settings of the pulse oximeter AFE at runtime through a
// serial terminal (USB or BLE) command-line interface.
//
// This program demonstrates:
//   - Startup and configuration of the AFE44XX
//   - Register inspection and modification
//   - Health checks and diagnostics
//   - Real-time acquisition of background subtracted IR and RED readings
//   - Saving and restoring settings (NVS preferences and RAM snapshot)
//   - Output of data and command responses over USB serial and/or BLE serial
//
// The AFE functions are organized into the following groups:
//   - Photodiode receiver settings
//     - Transimpedance amplifier feedback resistor and capacitor
//     - Second amplifier stage gain
//   - LED transmitter settings
//     - Infrared and red LED power settings
//   - Timing
//     - Program timing settings from the AFE4490 datasheet
//       Modify default settings by a linear factor but maintaining ADC reset pulse, sampling offset and conversion offset
//     - Averaging of readings
//   - All other hardware options
//
// Command Interface:
//   Type '?' for help menu listing all commands
//   Single-letter commands control the program
//   Commands can be followed by numbers to set parameter values
//
// Urs Utzinger, 2024, 2026
/******************************************************************************************************/

#include <Arduino.h>
#include <Preferences.h>
#include <stdlib.h>
#include <algorithm>
#include <atomic>
#include <SPI.h>
#include <cerrno>
#include "AfePanel.h"
#include "AfeProtocol.h"
#include "AfePulse.h"
#include "../../Common/PanelPages.h"
#include "afe44xx.h"
#include "logger.h"
#include "RingBuffer.h"
#include <BLESerial.h>
#include <Linereader.h>
#include <Wire.h>
#include "driver/rtc_io.h"
#include "driver/gpio.h"
#include "esp_sleep.h"
#include "esp_heap_caps.h"
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE == 0
#include <USB.h>
#endif

/******************************************************************************************************/
// Constants
/******************************************************************************************************/

// Default Log Level (can be changed at runtime)
// LOG_LEVEL_DEBUG, LOG_LEVEL_INFO, LOG_LEVEL_WARN,
// LOG_LEVEL_ERROR, LOG_LEVEL_CRITICAL, LOG_LEVEL_NONE
#define LOG_LEVEL LOG_LEVEL_INFO

constexpr char FIRMWARE_VERSION[] = "v0.1.1";
constexpr unsigned long BAUDRATE = 500000;
constexpr size_t SERIAL_OUTPUT_CHUNK_BYTES = 96;
constexpr size_t TELEMETRY_BACKLOG = 1024;
constexpr uint32_t BLE_STALL_MS = 5000;
constexpr uint8_t BLE_MODE_DEFAULT = 0;
constexpr int8_t BLE_PWR_AUTO = 127;
constexpr int8_t BLE_PWR_MIN = -24;
constexpr int8_t BLE_PWR_MAX = 9;
constexpr float kMinTimingFactor = 0.1f;
constexpr float kMaxTimingFactor = 8.0f;  // 64,000 timer clocks at the upper limit.

#if defined(ARDUINO_ADAFRUIT_FEATHER_ESP32S3) || defined(ARDUINO_ADAFRUIT_FEATHER_ESP32S3_NOPSRAM)
constexpr int RESET_PIN = 10, DRDY_PIN = 13, CS_PIN = 6, PDALARM_PIN = 12;
constexpr int LEDALARM_PIN = 9, DIAGEND_PIN = 11, PWDN_PIN = 5, BUTTON_PIN = 8;
#elif defined(CONFIG_IDF_TARGET_ESP32)
constexpr int RESET_PIN = 14, DRDY_PIN = 12, CS_PIN = 15, PDALARM_PIN = 32;
constexpr int LEDALARM_PIN = 26, DIAGEND_PIN = 27, PWDN_PIN = 25, BUTTON_PIN = 4;
#else
#error "Select Adafruit Feather ESP32-S3 or the classic ESP32 Thing Plus C pin profile."
#endif
static_assert(BUTTON_PIN != SDA && BUTTON_PIN != SCL && BUTTON_PIN != DRDY_PIN &&
              BUTTON_PIN != CS_PIN && BUTTON_PIN != PWDN_PIN, "Button conflicts with a peripheral");
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;
constexpr uint32_t BUTTON_LONG_PRESS_MS = 2000;
constexpr float BATTERY_LOW_PERCENT = 10;

/******************************************************************************************************/
// Global Configuration Variables
/******************************************************************************************************/

// AFE
//////////////////////////////////////////////////////////////////////////////////////////////
// these are needed for interactive user programming during runtime
/* Diagnostics */
uint32_t afe44xx_diag_status;         // holds results of the diagnosis function
/* Report data */
bool    data_reporting       = false; // continuously report IR and red measurements
const uint8_t DATA_OUT_SERIAL = 0x01U;
const uint8_t DATA_OUT_BLE    = 0x02U;
const uint8_t DATA_OUT_ALL    = DATA_OUT_SERIAL | DATA_OUT_BLE;
uint8_t data_output_mask      = DATA_OUT_SERIAL;  // where continuous data is sent
/* Receiver Stage  */
bool    afe44xx_sameGain     = true;  // AFE4490 uses LED2's receiver settings for both channels.
int8_t  afe44xx_stage2Gain1  = 0;     // stage 2 gain for LED1: -1 disable, 0=1, 1=1.5, 2=2, 2=3, 4=4
int16_t afe44xx_CF1          = 5;     // feedback capacitor on Photodiode amplifier for LED1: 5pF, 5..275pF
int16_t afe44xx_RF1          = 500;   // Feedback resistor on Photodiode amplifier for LED1: 500kOhm, -1..1000kOhm, -1 = 0kOhm
uint8_t afe44xx_Fc           = 0;     // Low pass filter edge frequency 0=500Hz or 1=1000Hz
uint8_t afe44xx_CAmbient     = 0;     // Photodiode ambient current 0..9 micro Amp, you can measure by blocking the PD with black tape, depends on temperature
int8_t  afe44xx_stage2Gain2  = 0;     // stage 2 gain for LED 2, -1 disable, 0=1, 1=1.5, 2=2, 2=3, 4=4, its better to increase power of LED than to increase this gain
int16_t afe44xx_CF2          = 5;     // Feedback capacitor: 5pF 0..275 pF, same as LED1
int16_t afe44xx_RF2          = 500;   // Feedback resistor: 500kOhm -1..1000kOhm, same as LED1
/* Transmitter Stage */
uint8_t afe44xx_txRefVoltage = 0;     // Reference votlage for LEDs 1=0.5V, 0,2=0.75V, 3=1V, higher Voltage results in more current which increases brightness of LED
uint8_t afe44xx_range        = 0;     // Current range for LEDs 0=hig, 1=low, 2=high, 3=off // low is 50, 75, 100 mA, high 100, 150, 200 mA depending on voltage reference
uint8_t afe44xx_led1Power    = 24;    // LED1 power 0..255, this should be adjusted for each measurement subject so that readings are larger than 1,048,576 (half of max reading (2^21-1))
uint8_t afe44xx_led2Power    = 24;    // LED2 power 0..255
/* Digitial IO mode */
bool    afe44xx_tristate     = false; // Output logic tri state should be enabled if more than one SPI device is attached to the SPI bus, when the device is inactive to reduce power consumption
bool    afe44xx_hbridge      = true;  // use h-bridge for LED driver, this should be the default default
uint8_t afe44xx_alarmpins    = 0b101; // Photodiode and LED alarm pins can indicate activity, e.g. show that LED is sampled or LED is converted, see options below
/* 
Alarmpins
  PD Alarm pin                LED Alarm pin
  0 Sample LED2 pulse         Sample LED1 pulse
  1 LED2 LED pulse            LED1 LED pulse
  2 Sample LED2 ambient pulse Sample LED1 ambient pulse
  3 LED2 convert              LED1 convert
  4 LED2 ambient convert      LED1 ambient convert
  5 None                      None
  6 None                      None
  7 None                      None 
*/
float   afe44xx_factor       = 1.0; // Timing factor e.g. 0.5 or 8, 1 default, the default factor results in 500 samples per second.
/* 
Timing
  With a factor of 1.0 the default timing for 8000 clock cycles occurs. 
  At 4Mhz clock rate this will result in 500 measurements per second,
  on both red and ir channel including backgroudn subtraction.
  If averaging is set other than 1, the data rate will be reduced by the numer of averages.
  The default timing is taken from data sheet example. ADC reset pulse length is not changed by factor.
  If factor is <1 you will receive more samples per second, if its larger you will receive less samples per second.
  */
/* Hardware configuration*/
bool    afe44xx_bypassADC    = false; // use internal ADC, the default
bool    afe44xx_powerRX      = true;  // power the photodiode circuit, it will not work otherwise
bool    afe44xx_powerTX      = true;  // power the LED driver, it will not work otherwise
bool    afe44xx_powerAFE     = true;  // power the device, it will not work otherwise
uint8_t afe44xx_numAverage   = 4;     // number of averages caculated for LED1,2 and ambient measurements, this occurs inside the AFE
bool    afe44xx_running      = false; // keep track if system is running
bool    afe44xx_shortDiag    = true;  // short diagnostic 8ms or long diagnostics 16ms
bool    afe44xx_useXTAL      = true;  // use external crystal, otherwise provide clock signal, usual design is with crystal

// Persistence
//////////////////////////////////////////////////////////////////////////////////////////////
// The AFE44XX registers are volatile and are lost at power down or reset. The sketch globals above
// are the source of truth: they are written to the registers by setup() and by applySettings().
// - NVS preferences (Ps, Pl, Pd, Pc) keep these globals across reboot, they are loaded at boot.
// - RAM snapshot ( "(" and ")" ) keeps a copy of these globals until reboot.
const uint16_t AFE_PREF_SCHEMA_VERSION = 2U;
const char     AFE_PREF_NAMESPACE[]    = "afe44xx";

// BLE device name, stored in NVS and applied when BLE starts at boot (Ln<name> command)
const size_t BLE_NAME_MAX = 21U;
char         ble_name[BLE_NAME_MAX + 1U] = "BLESerialDevice";
// BLE settings, stored in NVS together with the name and applied when BLE starts (Lb, Lm, Lt commands)
bool         ble_en   = true;                // BLE started at boot
uint8_t      ble_mode = BLE_MODE_DEFAULT;    // 0 Fast, 1 LowPower, 2 LongRange, 3 Balanced
int8_t       ble_pwr  = BLE_PWR_AUTO;        // transmit power in dBm (advertising, scanning and connection), BLE_PWR_AUTO = default of the mode
bool         ble_on   = false;               // BLE was started (ble_en and begin() succeeded)
uint32_t     ble_bytes_sent     = 0U;        // bytes written to the BLE link since boot
uint32_t     ble_stall_restarts = 0U;        // BLE restarted by the stall watchdog since boot

struct AfeSettings {
  uint8_t sameGain;
  int8_t  stage2Gain1, stage2Gain2;
  int16_t CF1, CF2, RF1, RF2;
  uint8_t Fc, CAmbient;
  uint8_t txRefVoltage, range, led1Power, led2Power;
  uint8_t tristate, hbridge, bypassADC, powerRX, powerTX, powerAFE, shortDiag, useXTAL;
  uint8_t alarmpins, numAverage;
  float   factor;
};

struct AfeHardwareOption {
  char on;
  char off;
  uint8_t AfeSettings::* field;
};

constexpr AfeHardwareOption kHardwareOptions[] = {
  {'G', 'g', &AfeSettings::sameGain},
  {'T', 't', &AfeSettings::tristate},
  {'H', 'h', &AfeSettings::hbridge},
  {'B', 'b', &AfeSettings::bypassADC},
  {'R', 'r', &AfeSettings::powerRX},
  {'L', 'l', &AfeSettings::powerTX},
  {'A', 'a', &AfeSettings::powerAFE},
};

enum class HardwareOptionResult { Invalid, Unchanged, Changed };

struct AfeProfile {
  uint16_t schema = AFE_PREF_SCHEMA_VERSION;
  AfeSettings afe{};
  char name[BLE_NAME_MAX + 1]{};
  uint8_t mode = 1, btMode = 0, usbDecimation = 1, btDecimation = 1, contrast = 0x8f;
  int8_t btPower = BLE_PWR_AUTO;
  uint8_t start = 1, btEnabled = 1, fastI2c = 0;
};

AfeProfile factoryProfile;

enum class ProfileRead { Missing, Invalid, Current, Legacy };

AfeSettings afe44xx_snapshot;
bool        afe44xx_snapshot_valid = false;

enum class CommandSource : uint8_t { UsbSerial, Ble };
enum class PendingAction : uint8_t { None, StopBle, RestartBle, Reboot, Sleep };
CommandSource active_command_source = CommandSource::UsbSerial;
CommandSource actionSource = CommandSource::UsbSerial;
PendingAction pendingAction = PendingAction::None;
uint32_t actionMs = 0;
bool actionStarted = false;
bool resumeAcquisition = false, resumeReporting = false, resumeBle = false;
bool buttonIgnoreRelease = false;
int buttonRaw = HIGH, buttonState = HIGH;
uint32_t buttonChangedMs = 0, buttonPressedMs = 0;
bool batteryPage = false;
bool oledEnabled = true;
uint32_t panelHz = 100000;
uint8_t panelContrast = 0x8f;
uint32_t lastPanelViewMs = 0;
uint32_t loopCount = 0, loopSampleMs = 0, loopsPerSecond = 0;

uint8_t measurementMode = 1; // Off, optical, optical + ratios, optical + ratios and interval.
bool autostart = true;
bool afeReady = false;
bool acquisitionRequested = false;
const char* afeFailure = "not initialized";
esp_sleep_wakeup_cause_t wakeCause;
bool loadedProfile = false;
bool bootAfeReady = false, bootAfeDefaults = false, bootBleReady = false, bleBootRequested = false;
bool panelWorkerStarted = false;
RTC_DATA_ATTR bool priorSleepAttempted = false;
RTC_DATA_ATTR bool priorOledOff = false;
RTC_DATA_ATTR bool priorBusClosed = false;
RTC_DATA_ATTR bool priorAfeHeld = false;

portMUX_TYPE drdyLock = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t drdyEdges = 0;
volatile uint32_t drdyTimestampUs = 0;
uint32_t consumedEdges = 0, missedEdges = 0, interruptedReads = 0, maxReadUs = 0;
uint32_t sample_count = 0, rateCount = 0, rateWindowUs = 0, startMs = 0;
uint32_t sampleTimestampUs = 0, lastSampleMs = 0, maxReadGapUs = 0;
float samplingRate = 0;
bool haveSample = false;
char tmpStr[256];
int32_t irRawValue = 0, redRawValue = 0, irAmbientValue = 0, redAmbientValue = 0, irValue = 0, redValue = 0;
AfePulse pulse;
uint32_t opticalPeriodUs = 2000;
bool usbBeatPending = false, bleBeatPending = false;

AfeOutput serial_output_buff, ble_output_buff;
AfeDiagnostics diagnostics, bleDiagnostics;
AfeReply reply;
BLESerial ble;
LineReader<128> ble_lr, serial_lr;
std::atomic<uint32_t> bleEvents{0};
uint32_t handledBleEvents = 0;
std::atomic<uint32_t> bleDisconnects{0};
uint32_t handledDisconnects = 0;
std::atomic<size_t> staleBleBytes{0};
bool bleSessionWrote = false;
bool bleClosingPeer = false;
bool usbReady = false, usbSession = false, usbDetachPending = false;
uint32_t usbDetachMs = 0;
uint8_t usbFactor = 1, bleFactor = 1;
uint32_t usbRows = 0, bleRows = 0, usbDrops = 0, bleDrops = 0, usbReplyLoss = 0, bleReplyLoss = 0;
uint32_t usbBytes = 0, lastBleTransmitted = 0, bleProgressMs = 0;
uint32_t usbSessions = 0;
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE == 0
std::atomic<uint32_t> usbMounts{0};
uint32_t handledUsbMounts = 0;
#endif

// Instantiate the device driver
//////////////////////////////////////////////////////////////////////////////////////////////
AFE44XX afe44xx(CS_PIN, PWDN_PIN, DRDY_PIN);

// The installed driver exposes high-level setters but no public register
// readback. Use its documented SPI framing for stopped configuration checks.
uint32_t afeRegisterTransfer(uint8_t address, uint32_t tx) {
  SPI.beginTransaction(SPISettings(AFE44XX_SPI_SPEED, MSBFIRST, SPI_MODE0));
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(address);
  uint32_t rx = SPI.transfer((tx >> 16) & 0xff);
  rx = (rx << 8) | SPI.transfer((tx >> 8) & 0xff);
  rx = (rx << 8) | SPI.transfer(tx & 0xff);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  return rx;
}

uint32_t readAfeRegister(uint8_t address) {
  afeRegisterTransfer(CONTROL0, SPI_READ_ENABLE);
  const uint32_t value = afeRegisterTransfer(address, 0);
  afeRegisterTransfer(CONTROL0, CLEAR);
  return value;
}

// The AFE driver keeps a single ready flag. Replace its ISR after starting the
// timer so the foreground can detect elapsed edges and overlapping reads.
void IRAM_ATTR recordDataReady() {
  const uint32_t stamp = micros();
  portENTER_CRITICAL_ISR(&drdyLock);
  drdyTimestampUs = stamp;
  ++drdyEdges;
  portEXIT_CRITICAL_ISR(&drdyLock);
}

void snapshotDrdy(uint32_t& edges, uint32_t& stamp) {
  portENTER_CRITICAL(&drdyLock);
  edges = drdyEdges;
  stamp = drdyTimestampUs;
  portEXIT_CRITICAL(&drdyLock);
}

void stopAcquisition() {
  if (afe44xx_running) afe44xx.stop();
  afe44xx_running = false;
  detachInterrupt(digitalPinToInterrupt(DRDY_PIN));
  haveSample = false;
  pulse.reset();
  usbBeatPending = bleBeatPending = false;
}

bool startAcquisition() {
  if (afe44xx_running) return true;
  if (measurementMode == 0 || !afeReady) return false;
  if (afe44xx_bypassADC || !afe44xx_powerAFE || !afe44xx_powerRX || !afe44xx_powerTX) {
    afeFailure = "Optical acquisition requires internal ADC and AFE/RX/TX power";
    return false;
  }
  uint32_t stamp;
  snapshotDrdy(consumedEdges, stamp);
  afe44xx.start(afe44xx_numAverage);
  attachInterrupt(digitalPinToInterrupt(DRDY_PIN), recordDataReady, FALLING);
  const uint32_t period = readAfeRegister(PRPCOUNT);
  const uint32_t control = readAfeRegister(CONTROL1);
  afe44xx_running = period > 0 && period <= 64000 && control != 0xffffff && (control & 0x100);
  if (afe44xx_running) opticalPeriodUs = (period + 4) / 4; // Round up at the nominal 4 MHz timer clock.
  haveSample = false;
  startMs = millis();
  rateCount = sample_count;
  rateWindowUs = micros();
  samplingRate = 0;
  if (!afe44xx_running) {
    afe44xx.stop();
    afeFailure = "timer start readback";
  } else {
    afeFailure = nullptr;
  }
  return afe44xx_running;
}

bool sampleFresh(uint32_t now) {
  const uint32_t limit = std::max<uint32_t>(100, static_cast<uint32_t>(8 * afe44xx_factor * afe44xx_numAverage));
  return haveSample && now - lastSampleMs <= limit;
}

bool appendRow(AfeOutput& queue, const char* row, int length, uint32_t& count, uint32_t& dropped) {
  if (length > 0 && queue.available() + length <= TELEMETRY_BACKLOG && queue.push(row, length) == size_t(length)) {
    ++count;
    return true;
  }
  ++dropped;
  return false;
}

bool atAdcRail(int32_t value) {
  return value <= -2097152 || value >= 2097151; // Signed 22-bit AFE conversion.
}

bool acquire() {
  if (!afe44xx_running) return false;
  uint32_t edges, stamp;
  snapshotDrdy(edges, stamp);
  const uint32_t pending = edges - consumedEdges;
  if (!pending) return false;
  consumedEdges = edges;
  missedEdges += pending - 1;
  const uint32_t started = micros();
  int32_t rawIr, rawRed, ambientIr, ambientRed, ir, red;
  afe44xx.getData(rawIr, rawRed, ambientIr, ambientRed, ir, red);
  maxReadUs = std::max(maxReadUs, micros() - started);
  uint32_t latest, ignored;
  snapshotDrdy(latest, ignored);
  if (latest != edges) {
    ++interruptedReads;
    return true; // The next pass reads the newest edge.
  }

  irRawValue = rawIr;
  redRawValue = rawRed;
  irAmbientValue = ambientIr;
  redAmbientValue = ambientRed;
  irValue = ir;
  redValue = red;
  if (haveSample) maxReadGapUs = std::max(maxReadGapUs, stamp - sampleTimestampUs);
  sampleTimestampUs = stamp;
  lastSampleMs = millis();
  haveSample = true;
  ++sample_count;
  const uint32_t nowUs = micros();
  if (nowUs - rateWindowUs >= 1000000) {
    samplingRate = (sample_count - rateCount) * 1000000.0f / (nowUs - rateWindowUs);
    rateWindowUs = nowUs;
    rateCount = sample_count;
  }
  if (measurementMode >= 2) {
    const bool clipped = atAdcRail(rawIr) || atAdcRail(rawRed) || atAdcRail(ambientIr) ||
                         atAdcRail(ambientRed) || atAdcRail(ir) || atAdcRail(red);
    if (pulse.update(stamp, ir, red, opticalPeriodUs, clipped)) usbBeatPending = bleBeatPending = true;
    if (!pulse.latest()) usbBeatPending = bleBeatPending = false;
  }
  if (!data_reporting) return true;
  const bool usb = (data_output_mask & DATA_OUT_SERIAL) && usbReady && (sample_count - 1) % usbFactor == 0;
  const bool bt = (data_output_mask & DATA_OUT_BLE) && ble_on && !bleClosingPeer && ble.isSubscribed() &&
                  handledBleEvents == bleEvents.load() && (sample_count - 1) % bleFactor == 0;
  if (usb || bt) {
    const auto* beat = pulse.latest();
    const auto writeRows = [&](const AfeBeatResult* fields, bool toUsb, bool toBle) {
      char row[112];
      const int length = formatOpticalRow(row, sizeof row, measurementMode, stamp, ir, red,
                                          ambientIr, ambientRed, rawIr, rawRed, fields);
      if (length <= 0 || size_t(length) >= sizeof row) return;
      if (toUsb && appendRow(serial_output_buff, row, length, usbRows, usbDrops) && fields) usbBeatPending = false;
      if (toBle && appendRow(ble_output_buff, row, length, bleRows, bleDrops) && fields) bleBeatPending = false;
    };
    const bool usbWithBeat = usb && usbBeatPending && beat;
    const bool bleWithBeat = bt && bleBeatPending && beat;
    if (usbWithBeat || bleWithBeat) writeRows(beat, usbWithBeat, bleWithBeat);
    if ((usb && !usbWithBeat) || (bt && !bleWithBeat)) writeRows(nullptr, usb && !usbWithBeat, bt && !bleWithBeat);
  }
  return true;
}

const char* bleModeName(int mode) {
  static const char* const names[] = {"Fast", "LowPower", "LongRange", "Balanced"};
  return names[mode];
}

void bleStart() {
  if (ble_on) return;
  ble.setPumpMode(BLESerial::PumpMode::Polling);
  static const BLESerial::Mode modes[] = {BLESerial::Mode::Fast, BLESerial::Mode::LowPower,
      BLESerial::Mode::LongRange, BLESerial::Mode::Balanced};
  ble_on = ble.begin(modes[ble_mode], ble_name, BLESerial::Security::None);
  if (!ble_on) {
    ble.end();
    LOGE("BLESerial begin failed");
    return;
  }
  ble.setDiagnosticOutput(bleDiagnostics);
  if (ble_pwr != BLE_PWR_AUTO) ble.setPower(ble_pwr, PWR_ALL);
  bleProgressMs = millis();
}

void clearBleSession(size_t staleBytes) {
  ble_lr.reset();
  for (size_t n = 0; n < staleBytes && ble.available() > 0; ++n) ble.read();
  ble_output_buff.clear();
  ble.discardPendingTx();
  bleSessionWrote = false;
}

void serviceBle(uint32_t now) {
  if (!ble_on) return;
  const uint32_t events = bleEvents.load();
  if (events != handledBleEvents) {
    handledBleEvents = events;
    const uint32_t disconnects = bleDisconnects.load();
    const bool connectedPeerEnded = disconnects != handledDisconnects || !ble.isConnected();
    handledDisconnects = disconnects;
    const bool close = !connectedPeerEnded && !bleClosingPeer && bleSessionWrote;
    clearBleSession(staleBleBytes.exchange(0));
    if (close) {
      bleClosingPeer = true;
      bleProgressMs = now;
      ble.disconnectClient();
    }
  }
  if (bleClosingPeer && !ble.isConnected()) bleClosingPeer = false;
  ble.update();
  const uint32_t sent = ble.getBytesTx();
  if (bleClosingPeer) {
    if (now - bleProgressMs >= 250) { ble.disconnectClient(); bleProgressMs = now; }
  } else if (sent != lastBleTransmitted || !ble.isSubscribed() || !ble.getTxUsed()) {
    lastBleTransmitted = sent;
    bleProgressMs = now;
  } else if (now - bleProgressMs >= BLE_STALL_MS) {
    ++ble_stall_restarts;
    clearBleSession(ble.getRxUsed());
    bleClosingPeer = true;
    ble.disconnectClient();
    bleProgressMs = now;
  }
}

void resetUsbSession() {
  serial_lr.reset();
  serial_output_buff.clear();
  diagnostics.reset();
  bleDiagnostics.reset();
  ++usbSessions;
}

void serviceUsb(uint32_t now) {
  usbReady = static_cast<bool>(Serial);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  #if ARDUINO_USB_MODE == 1
  const bool present = usbReady || Serial.isPlugged();
  #else
  const uint32_t mounts = usbMounts.load();
  if (mounts != handledUsbMounts) {
    if (usbSession) resetUsbSession();
    usbSession = true;
    handledUsbMounts = mounts;
  }
  const bool present = usbReady || static_cast<bool>(USB);
  #endif
  if (present) {
    usbSession = true;
    usbDetachPending = false;
  } else if (usbSession) {
    if (!usbDetachPending) { usbDetachMs = now; usbDetachPending = true; }
    else if (now - usbDetachMs >= 100) {
      resetUsbSession();
      usbSession = usbDetachPending = false;
    }
  }
#endif
}

void drainOutput() {
  char chunk[SERIAL_OUTPUT_CHUNK_BYTES];
  const int usbRoom = usbReady ? Serial.availableForWrite() : 0;
  if (usbRoom > 0) {
    const size_t bytes = serial_output_buff.peek(chunk, std::min(sizeof chunk, static_cast<size_t>(usbRoom)));
    if (bytes) {
      const size_t accepted = Serial.write(reinterpret_cast<const uint8_t*>(chunk), bytes);
      serial_output_buff.consume(accepted);
      usbBytes += accepted;
    }
  }
  if (ble_on && !bleClosingPeer && ble.isSubscribed() && ble.writeReady() &&
      handledBleEvents == bleEvents.load()) {
    const size_t bytes = ble_output_buff.peek(chunk, std::min(sizeof chunk, ble.writeAvailable()));
    if (bytes) {
      const size_t accepted = ble.writeNonBlocking(reinterpret_cast<const uint8_t*>(chunk), bytes);
      ble_output_buff.consume(accepted);
      ble_bytes_sent += accepted;
      if (accepted) bleSessionWrote = true;
    }
  }
}

void replyLine(const char* format, ...) {
  va_list args;
  va_start(args, format);
  logVPrintlnTo(reply, format, args);
  va_end(args);
}

void actionReply(bool ok, const char* format, ...) {
  if (logGetLevel() > (ok ? LOG_LEVEL_INFO : LOG_LEVEL_ERROR)) return;
  reply.setPrefix(ok ? "[INFO] " : "[ERROR] ");
  va_list args;
  va_start(args, format);
  logVPrintlnTo(reply, format, args);
  va_end(args);
  reply.setPrefix("[#] ");
}

void printDataOutputSettings() {
  replyLine("Telemetry %s | USB %s | BLE %s", data_reporting ? "on" : "off",
      data_output_mask & DATA_OUT_SERIAL ? "selected" : "off", data_output_mask & DATA_OUT_BLE ? "selected" : "off");
}

void scheduleAction(PendingAction action, CommandSource source) {
  pendingAction = action;
  actionSource = source;
  actionMs = millis();
  actionStarted = false;
}

// Persistence functions
//////////////////////////////////////////////////////////////////////////////////////////////

// Copy current settings globals into a struct
void captureSettings(AfeSettings &c) {
  c.sameGain = afe44xx_sameGain;
  c.stage2Gain1 = afe44xx_stage2Gain1; c.stage2Gain2 = afe44xx_stage2Gain2;
  c.CF1 = afe44xx_CF1; c.CF2 = afe44xx_CF2; c.RF1 = afe44xx_RF1; c.RF2 = afe44xx_RF2;
  c.Fc = afe44xx_Fc; c.CAmbient = afe44xx_CAmbient;
  c.txRefVoltage = afe44xx_txRefVoltage; c.range = afe44xx_range;
  c.led1Power = afe44xx_led1Power; c.led2Power = afe44xx_led2Power;
  c.tristate = afe44xx_tristate; c.hbridge = afe44xx_hbridge; c.bypassADC = afe44xx_bypassADC;
  c.powerRX = afe44xx_powerRX; c.powerTX = afe44xx_powerTX; c.powerAFE = afe44xx_powerAFE;
  c.shortDiag = afe44xx_shortDiag; c.useXTAL = afe44xx_useXTAL;
  c.alarmpins = afe44xx_alarmpins; c.numAverage = afe44xx_numAverage; c.factor = afe44xx_factor;
}

// Copy a struct into the settings globals (does not touch the AFE)
void restoreSettings(const AfeSettings &c) {
  afe44xx_sameGain = c.sameGain;
  afe44xx_stage2Gain1 = c.stage2Gain1; afe44xx_stage2Gain2 = c.stage2Gain2;
  afe44xx_CF1 = c.CF1; afe44xx_CF2 = c.CF2; afe44xx_RF1 = c.RF1; afe44xx_RF2 = c.RF2;
  afe44xx_Fc = c.Fc; afe44xx_CAmbient = c.CAmbient;
  afe44xx_txRefVoltage = c.txRefVoltage; afe44xx_range = c.range;
  afe44xx_led1Power = c.led1Power; afe44xx_led2Power = c.led2Power;
  afe44xx_tristate = c.tristate; afe44xx_hbridge = c.hbridge; afe44xx_bypassADC = c.bypassADC;
  afe44xx_powerRX = c.powerRX; afe44xx_powerTX = c.powerTX; afe44xx_powerAFE = c.powerAFE;
  afe44xx_shortDiag = c.shortDiag; afe44xx_useXTAL = c.useXTAL;
  afe44xx_alarmpins = c.alarmpins; afe44xx_numAverage = c.numAverage; afe44xx_factor = c.factor;
}


AfeProfile currentProfile() {
  AfeProfile profile{};
  captureSettings(profile.afe);
  strlcpy(profile.name, ble_name, sizeof profile.name);
  profile.mode = measurementMode;
  profile.start = autostart;
  profile.btEnabled = ble_en;
  profile.btMode = ble_mode;
  profile.btPower = ble_pwr;
  profile.usbDecimation = usbFactor;
  profile.btDecimation = bleFactor;
  profile.fastI2c = panelHz == 400000;
  profile.contrast = panelContrast;
  return profile;
}

bool validProfile(const AfeProfile& profile) {
  const auto& a = profile.afe;
  const uint8_t flags[] = {profile.start, profile.btEnabled, profile.fastI2c, a.sameGain, a.tristate,
      a.hbridge, a.bypassADC, a.powerRX, a.powerTX, a.powerAFE, a.shortDiag, a.useXTAL};
  const size_t length = strnlen(profile.name, sizeof profile.name);
  return profile.schema == AFE_PREF_SCHEMA_VERSION && length > 0 && length <= BLE_NAME_MAX &&
      std::all_of(std::begin(flags), std::end(flags), [](uint8_t value) { return value <= 1; }) &&
      std::all_of(profile.name, profile.name + length, [](char c) { return c >= 32 && c < 127; }) &&
      profile.mode <= kLastMeasurementMode && profile.btMode <= 3 && profile.usbDecimation && profile.btDecimation &&
      (profile.btPower == BLE_PWR_AUTO || (profile.btPower >= BLE_PWR_MIN && profile.btPower <= BLE_PWR_MAX)) &&
      a.stage2Gain1 >= -1 && a.stage2Gain1 <= 4 && a.stage2Gain2 >= -1 && a.stage2Gain2 <= 4 &&
      a.CF1 >= 0 && a.CF1 <= 275 && a.CF2 >= 0 && a.CF2 <= 275 &&
      a.RF1 >= -1 && a.RF1 <= 1000 && a.RF2 >= -1 && a.RF2 <= 1000 &&
      a.Fc <= 1 && a.CAmbient <= 10 && a.txRefVoltage <= 3 && a.range <= 3 &&
      a.alarmpins <= 7 && a.numAverage >= 1 && a.numAverage <= 16 &&
      a.factor >= kMinTimingFactor && a.factor <= kMaxTimingFactor;
}

void useProfile(const AfeProfile& profile) {
  restoreSettings(profile.afe);
  strlcpy(ble_name, profile.name, sizeof ble_name);
  measurementMode = profile.mode;
  autostart = profile.start;
  ble_en = profile.btEnabled;
  ble_mode = profile.btMode;
  ble_pwr = profile.btPower;
  usbFactor = profile.usbDecimation;
  bleFactor = profile.btDecimation;
  panelHz = profile.fastI2c ? 400000 : 100000;
  panelContrast = profile.contrast;
}

bool savePreferencesProfile() {
  Preferences prefs;
  const AfeProfile profile = currentProfile();
  if (!validProfile(profile) || !prefs.begin(AFE_PREF_NAMESPACE, false)) return false;
  const bool written = prefs.putBytes("profile", &profile, sizeof profile) == sizeof profile;
  AfeProfile check{};
  const bool verified = written && prefs.getBytes("profile", &check, sizeof check) == sizeof check &&
                        memcmp(&profile, &check, sizeof profile) == 0;
  prefs.end();
  return verified;
}


// Load settings from NVS into globals; values are range checked, invalid ones keep the current value.
ProfileRead readPreferencesProfile(AfeProfile& profile) {
  Preferences prefs;
  if (!prefs.begin(AFE_PREF_NAMESPACE, true)) return ProfileRead::Missing;
  if (prefs.isKey("profile")) {
    const bool valid = prefs.getBytesLength("profile") == sizeof profile &&
        prefs.getBytes("profile", &profile, sizeof profile) == sizeof profile && validProfile(profile);
    prefs.end();
    return valid ? ProfileRead::Current : ProfileRead::Invalid;
  }
  const uint16_t legacySchema = prefs.getUShort("schema", 0U);
  if (legacySchema != 1) {
    prefs.end();
    return legacySchema == 0 ? ProfileRead::Missing : ProfileRead::Invalid;
  }
  profile = factoryProfile;
  auto& c = profile.afe;
  c.sameGain    = prefs.getBool("sameGain", c.sameGain);
  c.stage2Gain1 = prefs.getChar("s2g1", c.stage2Gain1); if (c.stage2Gain1 < -1 || c.stage2Gain1 > 4) c.stage2Gain1 = factoryProfile.afe.stage2Gain1;
  c.stage2Gain2 = prefs.getChar("s2g2", c.stage2Gain2); if (c.stage2Gain2 < -1 || c.stage2Gain2 > 4) c.stage2Gain2 = factoryProfile.afe.stage2Gain2;
  c.CF1 = prefs.getShort("cf1", c.CF1); if (c.CF1 < 0 || c.CF1 > 275)   c.CF1 = factoryProfile.afe.CF1;
  c.CF2 = prefs.getShort("cf2", c.CF2); if (c.CF2 < 0 || c.CF2 > 275)   c.CF2 = factoryProfile.afe.CF2;
  c.RF1 = prefs.getShort("rf1", c.RF1); if (c.RF1 < -1 || c.RF1 > 1000) c.RF1 = factoryProfile.afe.RF1;
  c.RF2 = prefs.getShort("rf2", c.RF2); if (c.RF2 < -1 || c.RF2 > 1000) c.RF2 = factoryProfile.afe.RF2;
  c.Fc       = prefs.getUChar("fc", c.Fc);        if (c.Fc > 1)        c.Fc = factoryProfile.afe.Fc;
  c.CAmbient = prefs.getUChar("camb", c.CAmbient); if (c.CAmbient > 10) c.CAmbient = factoryProfile.afe.CAmbient;
  c.txRefVoltage = prefs.getUChar("txref", c.txRefVoltage); if (c.txRefVoltage > 3) c.txRefVoltage = factoryProfile.afe.txRefVoltage;
  c.range        = prefs.getUChar("range", c.range);        if (c.range > 3)        c.range = factoryProfile.afe.range;
  c.led1Power = prefs.getUChar("led1", c.led1Power);
  c.led2Power = prefs.getUChar("led2", c.led2Power);
  c.tristate  = prefs.getBool("tristate", c.tristate);
  c.hbridge   = prefs.getBool("hbridge", c.hbridge);
  c.bypassADC = prefs.getBool("bypass", c.bypassADC);
  c.powerRX   = prefs.getBool("pwrrx", c.powerRX);
  c.powerTX   = prefs.getBool("pwrtx", c.powerTX);
  c.powerAFE  = prefs.getBool("pwrafe", c.powerAFE);
  c.shortDiag = prefs.getBool("shortdiag", c.shortDiag);
  c.useXTAL   = prefs.getBool("xtal", c.useXTAL);
  c.alarmpins = prefs.getUChar("alarm", c.alarmpins); if (c.alarmpins > 7) c.alarmpins = factoryProfile.afe.alarmpins;
  c.numAverage = prefs.getUChar("navg", c.numAverage); if (c.numAverage < 1 || c.numAverage > 16) c.numAverage = factoryProfile.afe.numAverage;
  c.factor = prefs.getFloat("factor", c.factor); if (!(c.factor >= kMinTimingFactor && c.factor <= kMaxTimingFactor)) c.factor = factoryProfile.afe.factor;
  const String legacyName = prefs.getString("ble_name", profile.name);
  if (legacyName.length() && std::all_of(legacyName.begin(), legacyName.end(), [](char ch) { return ch >= 32 && ch < 127; }))
    strlcpy(profile.name, legacyName.c_str(), sizeof profile.name);
  profile.btEnabled = prefs.getBool("ble_en", profile.btEnabled);
  const uint8_t mode = prefs.getUChar("ble_mode", profile.btMode);
  const int8_t power = prefs.getChar("ble_pwr", profile.btPower);
  if (mode <= 3) profile.btMode = mode;
  if (power == BLE_PWR_AUTO || (power >= BLE_PWR_MIN && power <= BLE_PWR_MAX)) profile.btPower = power;
  prefs.end();
  return validProfile(profile) ? ProfileRead::Legacy : ProfileRead::Invalid;
}

bool clearPreferencesProfile() {
  Preferences prefs;
  if (!prefs.begin(AFE_PREF_NAMESPACE, false)) return false;
  const bool ok = prefs.clear();
  prefs.end();
  return ok;
}

// The installed driver's setLEDdriver() has no success return. Program and
// check the AFE4490 fields here before accepting a configuration change.
bool configureLedDrive() {
  constexpr uint32_t refMask = 0x03u << 17;
  constexpr uint32_t driveMask = 0x03ffffu;
  constexpr uint32_t refCodes[] = {0, 1, 3, 2};
  if (afe44xx_txRefVoltage >= 4 || afe44xx_range >= 4) return false;
  const uint32_t ref = refCodes[afe44xx_txRefVoltage] << 17;
  const uint32_t drive = (uint32_t(afe44xx_range) << 16) |
                         (uint32_t(afe44xx_led1Power) << 8) | afe44xx_led2Power;
  afeRegisterTransfer(CONTROL2, (readAfeRegister(CONTROL2) & ~refMask) | ref);
  afeRegisterTransfer(LEDCNTRL, drive);
  return (readAfeRegister(CONTROL2) & refMask) == ref &&
         (readAfeRegister(LEDCNTRL) & driveMask) == drive;
}

// Check driver-returning setters and verify the timing register over SPI.
bool configureAfe() {
  afe44xx.clearCNTRL0();
  afe44xx.bypassADC(afe44xx_bypassADC);
  afe44xx.setOscillator(afe44xx_useXTAL);
  afe44xx.setShortDiagnostic(afe44xx_shortDiag);
  afe44xx.setTristate(afe44xx_tristate);
  afe44xx.setHbridge(afe44xx_hbridge);
  afe44xx.setPowerAFE(afe44xx_powerAFE);
  afe44xx.setPowerRX(afe44xx_powerRX);
  afe44xx.setPowerTX(afe44xx_powerTX);
  const bool configured =
    afe44xx.setTimers(afe44xx_factor) == 0 &&
    afe44xx.setAlarmpins(afe44xx_alarmpins) == 0 &&
    afe44xx.setSameGain(afe44xx_sameGain) == 0 &&
    afe44xx.setFirstStageFeedbackCapacitor(afe44xx_CF1, 1) == 0 &&
    afe44xx.setFirstStageFeedbackCapacitor(afe44xx_CF2, 2) == 0 &&
    afe44xx.setFirstStageFeedbackResistor(std::max(0, int(afe44xx_RF1)), 1) == 0 &&
    afe44xx.setFirstStageFeedbackResistor(std::max(0, int(afe44xx_RF2)), 2) == 0 &&
    afe44xx.setFirstStageCutOffFrequency(afe44xx_Fc) == 0 &&
    afe44xx.setSecondStageGain(std::max(0, int(afe44xx_stage2Gain1)), afe44xx_stage2Gain1 >= 0, 1) == 0 &&
    afe44xx.setSecondStageGain(std::max(0, int(afe44xx_stage2Gain2)), afe44xx_stage2Gain2 >= 0, 2) == 0 &&
    afe44xx.setCancellationCurrent(afe44xx_CAmbient) == 0;
  if (!configured || readAfeRegister(PRPCOUNT) != uint32_t(afe44xx_factor * 8000.0) - 1) {
    afeFailure = "AFE configuration/timing readback";
    return false;
  }
  if (!configureLedDrive()) {
    afeFailure = "AFE LED drive readback";
    return false;
  }
  afeFailure = nullptr;
  return true;
}

bool applySettings(bool run) {
  stopAcquisition();
  afeReady = configureAfe();
  return afeReady && (!run || measurementMode == 0 || startAcquisition());
}

bool applyProfile(const AfeProfile& profile) {
  const auto previous = currentProfile();
  const bool wasRunning = afe44xx_running;
  useProfile(profile);
  const bool canRun = !profile.afe.bypassADC && profile.afe.powerAFE && profile.afe.powerRX && profile.afe.powerTX;
  if (!applySettings(wasRunning && canRun)) {
    useProfile(previous);
    if (!applySettings(wasRunning)) afeFailure = "profile rollback failed";
    return false;
  }
  acquisitionRequested = wasRunning && canRun && measurementMode != 0;
  configureAfePanel(panelHz, oledEnabled, panelContrast);
  if (ble_on && !ble_en) scheduleAction(PendingAction::StopBle, active_command_source);
  else if (!ble_on && ble_en) bleStart();
  else if (ble_on && (ble_mode != previous.btMode || ble_pwr != previous.btPower || strcmp(ble_name, previous.name)))
    scheduleAction(PendingAction::RestartBle, active_command_source);
  return true;
}

void printProfile(const AfeProfile& profile) {
  const auto& a = profile.afe;
  replyLine("m%u\nA%u\n%s\nLbm%u", profile.mode, profile.start, profile.btEnabled ? "LB" : "Lb", profile.btMode);
  replyLine("Lbn%s", profile.name);
  if (profile.btPower == BLE_PWR_AUTO) replyLine("Lbpd");
  else replyLine("Lbp%d", profile.btPower);
  replyLine("Lsa%u\nLba%u\n%s\nOc%u", profile.usbDecimation, profile.btDecimation, profile.fastI2c ? "LI" : "Li", profile.contrast);
  replyLine("Ma%u\nMt%g\nMp%u", a.numAverage, a.factor, a.alarmpins);
  replyLine("Rg1%d\nRg2%d\nRC1%d\nRC2%d\nRR1%d\nRR2%d", a.stage2Gain1, a.stage2Gain2, a.CF1, a.CF2, a.RF1, a.RF2);
  replyLine("RFC%u\nRFB%u\nTV%u\nTC%u\nLP1%u\nLP2%u", a.Fc, a.CAmbient, a.txRefVoltage, a.range, a.led1Power, a.led2Power);
  for (const auto& option : kHardwareOptions)
    replyLine("Xt%c", a.*option.field ? option.on : option.off);
}

// Retain a stable, copyable subset of the optical settings on both links.
// Commands and operator replies
void helpMenu() {
  replyLine("===================================================================================");
  constexpr char title[] = "| MediBrick AFE44XX Firmware ";
  constexpr size_t lastColumn = 82;
  static_assert(sizeof(title) + sizeof(FIRMWARE_VERSION) - 2 <= lastColumn, "Help title is too wide");
  reply.print(title);
  reply.print(FIRMWARE_VERSION);
  for (size_t column = sizeof(title) + sizeof(FIRMWARE_VERSION) - 2; column < lastColumn; ++column)
    reply.write(' ');
  reply.write('|');
  reply.write('\n');
  replyLine("===================================================================================");
  replyLine("| GENERAL COMMANDS                       | DATA AND START/STOP                    |");
  replyLine("|----------------------------------------|----------------------------------------|");
  replyLine("| ?: show this help                      | z: toggle telemetry                    |");
  replyLine("| s: show current settings               | zS / zs: USB telemetry on / off        |");
  replyLine("| i: boot report and live diagnostics    | zB / zb: BLE telemetry on / off        |");
  replyLine("| x: reboot after shutdown               | zA / za: both links on / off           |");
  replyLine("| Button: tap to change OLED page        | > / < / .: start / stop / toggle       |");
  replyLine("|  hold 2 s and release to sleep         | H: show CSV fields                     |");
  replyLine("| l / l<0-5>: show / set log level       | P: show one cached optical sample      |");
  replyLine("|  0 debug, 1 info (default), 2 warning  | A / A0 / A1: show / disable / enable   |");
  replyLine("|  3 error, 4 critical, 5 none           |  acquisition autostart (default on)    |");
  replyLine("|========================================|========================================|");
  replyLine("| PERSISTENCE                            | MEASUREMENT MODES                      |");
  replyLine("|----------------------------------------|----------------------------------------|");
  replyLine("| Ps: save settings                      | m: show selected mode                  |");
  replyLine("| Pl: apply saved settings               | m0: stop acquisition and select Off    |");
  replyLine("| Pd: show saved settings                | m1: select and start optical capture   |");
  replyLine("| Pc: clear saved settings               | m2: optical with AC/DC ratios          |");
  replyLine("| Pr: restore factory defaults in RAM    | m3: m2 with IR trough interval         |");
  replyLine("| ( / ): save / restore optical snapshot |  default mode is m1                    |");
  replyLine("|========================================|========================================|");
  replyLine("| AFE TIMING AND DIAGNOSTICS             | RECEIVER                               |");
  replyLine("|----------------------------------------|----------------------------------------|");
  replyLine("| Ma<1-16>: NUMAV code (default 4)       | Rg1/Rg2<-1..4>: stage 2 gain (0)       |");
  replyLine("| Mt<0.1-8>: timing factor (default 1)   |  -1 disables; 0 is 1x gain             |");
  replyLine("| Mp<0-7>: alarm mode (default 5)        | RC1/RC2<0-275>: feedback cap (5 pF)    |");
  replyLine("| a: apply current AFE settings          | RR1/RR2<-1..1000>: feedback R (500 kΩ) |");
  replyLine("| w: reset AFE and leave paused          | RFC0 / RFC1: 500 / 1000 Hz (500 Hz)    |");
  replyLine("| h: run diagnostics and check timing    | RFB<0-10>: cancellation in µA (0)      |");
  replyLine("| t: read diagnostic register            |                                        |");
  replyLine("| r / p: dump AFE / timing registers     |                                        |");
  replyLine("| c: reset acquisition counters          |                                        |");
  replyLine("|========================================|========================================|");
  replyLine("| TRANSMITTER                            | HARDWARE OPTIONS                       |");
  replyLine("|----------------------------------------|----------------------------------------|");
  replyLine("| TV<0-3>: LED reference (TV0, 0.75 V)   | XtG/g: shared / separate receiver gain |");
  replyLine("| TC<0-3>: current range (TC0)           |  shared uses LED2 (default)            |");
  replyLine("| LP1/LP2<0-255>: LED drive (24 each)    | XtT/t: tri-state on / off (off)        |");
  replyLine("| XtR/r: RX power on / off (on)          | XtH/h: H-bridge / push-pull (H-bridge) |");
  replyLine("| XtL/l: TX power on / off (on)          | XtB/b: ADC bypass on / off (off)       |");
  replyLine("| XtA/a: AFE power on / off (on)         |                                        |");
  replyLine("|========================================|========================================|");
  replyLine("| OLED                                   | I2C                                    |");
  replyLine("|----------------------------------------|----------------------------------------|");
  replyLine("| O / o: OLED on / off for this session  | Li / LI: 100 / 400 kHz (100 kHz)       |");
  replyLine("| Oc / Oc<0-255>: contrast (143)         | Lir: restart panel I2C at its clock    |");
  replyLine("|========================================|========================================|");
  replyLine("| USB                                    | BLUETOOTH                              |");
  replyLine("|----------------------------------------|----------------------------------------|");
  replyLine("| Lss: USB status                        | LB / Lb: start / stop BLE (default on) |");
  replyLine("| Lsa / Lsa<1-255>: decimation (1)       | Lbs: BLE status                        |");
  replyLine("| Lsr: nominal USB row rate              | Lba / Lba<1-255>: decimation (1)       |");
  replyLine("|  Bridge baud: 500000                   | Lbr: nominal BLE row rate              |");
  replyLine("|                                        | Lbm<0-3>: mode (default 0, Fast)       |");
  replyLine("|                                        |  1 LowPower, 2 LongRange, 3 Balanced   |");
  replyLine("|                                        |  changing mode restarts active BLE     |");
  replyLine("|                                        | Lbn<name>: name at next BLE start      |");
  replyLine("|                                        |  1-21 ASCII; default BLESerialDevice   |");
  replyLine("|                                        | Lbp<-24..9>: BLE power in dBm          |");
  replyLine("|                                        | Lbpd: restore power for current mode   |");
  replyLine("|========================================|========================================|");
  replyLine("| Save settings with Ps to restore them at boot.                                  |");
  replyLine("===================================================================================");
}

float nominalDrdyRate() {
  return 500.0f / afe44xx_factor;
}

void printLink(bool usb) {
  if (usb) {
    replyLine("USB ready %u | queued %u | rows %lu | drops %lu | reply losses %lu | bytes accepted %lu | session resets %lu",
              usbReady, unsigned(serial_output_buff.available()), (unsigned long)usbRows, (unsigned long)usbDrops,
              (unsigned long)usbReplyLoss, (unsigned long)usbBytes, (unsigned long)usbSessions);
  } else {
    replyLine("BLE %s | pending %u | library TX %u | rows %lu | drops %lu | reply losses %lu",
              !ble_on ? "off" : ble.isSubscribed() ? "subscribed" : ble.isConnected() ? "connected" : "advertising",
              unsigned(ble_output_buff.available()), unsigned(ble.getTxUsed()), (unsigned long)bleRows,
              (unsigned long)bleDrops, (unsigned long)bleReplyLoss);
    replyLine("Bytes accepted by BLESerial %lu | submitted %lu | stall recoveries %lu | library drops %lu",
              (unsigned long)ble_bytes_sent, (unsigned long)ble.getBytesTx(), (unsigned long)ble_stall_restarts, (unsigned long)ble.getTxDrops());
  }
}

void printInfo() {
  uint32_t edges, stamp;
  snapshotDrdy(edges, stamp);
  const auto panel = afePanelStatus();
  replyLine("MediBrick AFE44XX %s | %s | uptime %lu s | wake cause %d", FIRMWARE_VERSION,
            ARDUINO_BOARD, millis() / 1000UL, int(wakeCause));
  replyLine("Boot profile %s | panel worker %s | AFE boot %s | BLE boot %s",
            loadedProfile ? "saved" : "factory", panelWorkerStarted ? "started" : "failed",
            bootAfeDefaults ? "factory fallback" : bootAfeReady ? "ready" : "failed", bootBleReady ? "started" : bleBootRequested ? "failed" : "disabled");
  replyLine("Mode m%u | requested %s | running %s | A%u | AFE %s", measurementMode,
            acquisitionRequested ? "yes" : "no", afe44xx_running ? "yes" : "no",
            autostart, afeFailure ? afeFailure : afeReady ? "ready" : "unavailable");
  if (haveSample) replyLine("Latest accepted sample %lu ms ago%s", millis() - lastSampleMs, sampleFresh(millis()) ? "" : " (stale)");
  else replyLine("Latest accepted sample unavailable");
  replyLine("DRDY %lu | accepted %lu | missed edges %lu | interrupted reads %lu",
            (unsigned long)edges, (unsigned long)sample_count, (unsigned long)missedEdges, (unsigned long)interruptedReads);
  replyLine("Nominal DRDY %.2f Hz | observed accepted %.2f Hz (at least 1 s window) | max read %lu us | max sample gap %lu us",
            nominalDrdyRate(), samplingRate, (unsigned long)maxReadUs, (unsigned long)maxReadGapUs);
  replyLine("Pin alarms PD %d LED %d DIAGEND %d | last diagnostic 0x%06lx",
            digitalRead(PDALARM_PIN), digitalRead(LEDALARM_PIN), digitalRead(DIAGEND_PIN), (unsigned long)afe44xx_diag_status);
  replyLine("I2C configured %lu Hz | active %lu Hz | restart %lu (%s)",
            (unsigned long)panelHz, (unsigned long)panel.activeHz, (unsigned long)panel.recovered, panel.restartOk ? "OK" : "unavailable");
  replyLine("Gauge %s | OLED %s | gauge errors %lu max %lu us | OLED errors %lu max %lu us | frame bytes %lu",
            panel.gauge ? "ready" : "unavailable", !oledEnabled ? "off" : panel.oled ? "ready" : "unavailable",
            (unsigned long)panel.gaugeErrors, (unsigned long)panel.maxGaugeUs, (unsigned long)panel.oledErrors,
            (unsigned long)panel.maxOledUs, (unsigned long)panel.frameBytes);
  if (panel.fresh && panel.voltage > 2.5f) replyLine("Battery %.0f%% %.2f V %+.1f%%/h", panel.percent, panel.voltage, panel.rate);
  else replyLine("Battery %s", panel.fresh ? "absent" : panel.hadBattery ? "stale" : "unavailable");
  replyLine("Automatic low-battery cutoff disabled (external power unsensed)");
  if (priorSleepAttempted) replyLine("Previous shutdown: OLED off %u I2C closed %u AFE held down %u",
                                     priorOledOff, priorBusClosed, priorAfeHeld);
  replyLine("Free heap %lu bytes | minimum %lu bytes | diagnostic line drops %lu",
            (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(), (unsigned long)(diagnostics.lost() + bleDiagnostics.lost()));
  replyLine("Largest internal 8-bit heap block %lu bytes | foreground passes/s %lu",
            (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
            (unsigned long)loopsPerSecond);
  printDataOutputSettings();
  printLink(true);
  printLink(false);
}

bool parseInt(const char* text, long low, long high, long& value) {
  if (!*text || isspace(static_cast<unsigned char>(*text))) return false;
  errno = 0;
  char* end;
  value = strtol(text, &end, 10);
  return end != text && !*end && errno != ERANGE && value >= low && value <= high;
}

bool parseTiming(const char* text, float& value) {
  if (!*text || isspace(static_cast<unsigned char>(*text))) return false;
  errno = 0;
  char* end;
  value = strtof(text, &end);
  return end != text && !*end && errno != ERANGE && value >= kMinTimingFactor && value <= kMaxTimingFactor;
}

bool startsWith(const char* command, const char* prefix) {
  return strncmp(command, prefix, strlen(prefix)) == 0;
}

bool applyOptical(const AfeSettings& next) {
  AfeSettings previous{};
  captureSettings(previous);
  const bool running = afe44xx_running;
  restoreSettings(next);
  const bool canRun = !next.bypassADC && next.powerAFE && next.powerRX && next.powerTX;
  if (applySettings(running && canRun)) {
    if (!canRun) acquisitionRequested = false;
    return true;
  }
  restoreSettings(previous);
  if (!applySettings(running)) afeFailure = "optical settings rollback failed";
  return false;
}

HardwareOptionResult setHardwareOption(const char* option, AfeSettings& settings) {
  if (!option[0] || option[1]) return HardwareOptionResult::Invalid;
  for (const auto& entry : kHardwareOptions) {
    if (option[0] != entry.on && option[0] != entry.off) continue;
    const bool enabled = option[0] == entry.on;
    auto& flag = settings.*entry.field;
    if (flag == enabled) return HardwareOptionResult::Unchanged;
    flag = enabled;
    return HardwareOptionResult::Changed;
  }
  return HardwareOptionResult::Invalid;
}

bool handleOptical(const char* command) {
  AfeSettings next{};
  captureSettings(next);
  long number;
  auto integer = [&](size_t prefix, long lo, long hi) { return parseInt(command + prefix, lo, hi, number); };
  bool valid = false;
  if (startsWith(command, "Ma")) {
    if ((valid = integer(2, 1, 16))) next.numAverage = number;
  } else if (startsWith(command, "Mt")) {
    valid = parseTiming(command + 2, next.factor);
  } else if (startsWith(command, "Mp")) {
    if ((valid = integer(2, 0, 7))) next.alarmpins = number;
  } else if (startsWith(command, "RFC")) {
    if ((valid = integer(3, 0, 1))) next.Fc = number;
  } else if (startsWith(command, "RFB")) {
    if ((valid = integer(3, 0, 10))) next.CAmbient = number;
  } else if (startsWith(command, "TV")) {
    if ((valid = integer(2, 0, 3))) next.txRefVoltage = number;
  } else if (startsWith(command, "TC")) {
    if ((valid = integer(2, 0, 3))) next.range = number;
  } else if (startsWith(command, "Xt")) {
    const auto result = setHardwareOption(command + 2, next);
    if (result == HardwareOptionResult::Invalid) {
      actionReply(false, "Use XtG/g, XtT/t, XtH/h, XtB/b, XtR/r, XtL/l, or XtA/a");
      return true;
    }
    if (result == HardwareOptionResult::Unchanged) {
      actionReply(true, "%s already selected", command);
      return true;
    }
    valid = true;
  } else if (startsWith(command, "Rg1") || startsWith(command, "Rg2")) {
    if ((valid = integer(3, -1, 4))) (command[2] == '1' ? next.stage2Gain1 : next.stage2Gain2) = number;
  } else if (startsWith(command, "RC1") || startsWith(command, "RC2")) {
    if ((valid = integer(3, 0, 275))) (command[2] == '1' ? next.CF1 : next.CF2) = number;
  } else if (startsWith(command, "RR1") || startsWith(command, "RR2")) {
    if ((valid = integer(3, -1, 1000))) (command[2] == '1' ? next.RF1 : next.RF2) = number;
  } else if (startsWith(command, "LP1") || startsWith(command, "LP2")) {
    if ((valid = integer(3, 0, 255))) (command[2] == '1' ? next.led1Power : next.led2Power) = number;
  } else {
    return false;
  }
  if (!valid) actionReply(false, "Invalid argument. See ? for supported ranges.");
  else if (applyOptical(next)) actionReply(true, "Applied %s", command);
  else actionReply(false, "AFE rejected the setting. See i for recovery status.");
  return true;
}

bool handleLink(const char* command) {
  long value;
  if (!strcmp(command, "LB") || !strcmp(command, "Lb")) {
    ble_en = command[1] == 'B';
    if (ble_en) bleStart();
    else if (ble_on) scheduleAction(PendingAction::StopBle, active_command_source);
    replyLine("BLE %s", ble_en ? ble_on ? "on" : "unavailable" : "stopping");
  } else if (!strcmp(command, "Lss") || !strcmp(command, "Lbs")) {
    printLink(command[1] == 's');
  } else if (!strcmp(command, "Lsr") || !strcmp(command, "Lbr")) {
    replyLine("Nominal %.2f rows/s from configured DRDY, before misses or drops",
              nominalDrdyRate() / (command[1] == 's' ? usbFactor : bleFactor));
  } else if (startsWith(command, "Lsa") || startsWith(command, "Lba")) {
    auto& factor = command[1] == 's' ? usbFactor : bleFactor;
    if (!command[3]) replyLine("%.3s%u", command, factor);
    else if (parseInt(command + 3, 1, 255, value)) {
      factor = value;
      replyLine("%.3s%u", command, factor);
    } else replyLine("Decimation must be 1-255");
  } else if (startsWith(command, "Lbn")) {
    const char* name = command + 3;
    while (*name == ' ' || *name == '\t') ++name;
    const size_t length = strlen(name);
    if (!length || !std::all_of(name, name + length, [](char c) { return c >= 32 && c < 127; })) {
      replyLine("Provide a printable ASCII BLE name");
    } else {
      strlcpy(ble_name, name, sizeof ble_name);
      replyLine("BLE name '%s'%s, applied at next BLE start", ble_name, length > BLE_NAME_MAX ? " (shortened)" : "");
    }
  } else if (startsWith(command, "Lbm")) {
    if (parseInt(command + 3, 0, 3, value)) {
      const bool changed = ble_mode != value;
      ble_mode = value;
      if (ble_on && changed) scheduleAction(PendingAction::RestartBle, active_command_source);
      replyLine("BLE mode %s%s", bleModeName(ble_mode), ble_on && changed ? ", restarting" : "");
    } else replyLine("BLE mode must be 0-3");
  } else if (startsWith(command, "Lbp")) {
    const bool defaults = !strcmp(command, "Lbpd");
    if (defaults || parseInt(command + 3, BLE_PWR_MIN, BLE_PWR_MAX, value)) {
      const int8_t power = defaults ? BLE_PWR_AUTO : static_cast<int8_t>(value);
      if (ble_on && power != ble_pwr) {
        if (defaults) scheduleAction(PendingAction::RestartBle, active_command_source);
        else ble.setPower(power, PWR_ALL);
      }
      ble_pwr = power;
      if (defaults) replyLine("BLE mode default power");
      else replyLine("BLE power %d dBm", ble_pwr);
    } else replyLine("Use Lbp<-24..9> or Lbpd");
  } else if (!strcmp(command, "Li") || !strcmp(command, "LI") || !strcmp(command, "Lir")) {
    const bool restart = command[2] == 'r';
    if (!restart) panelHz = command[1] == 'i' ? 100000 : 400000;
    configureAfePanel(panelHz, oledEnabled, panelContrast, restart);
    replyLine("Panel I2C requested at %lu Hz. See i for result.", (unsigned long)panelHz);
  } else return false;
  return true;
}

void command(const char* text) {
  long value;
  if (!strcmp(text, "?")) helpMenu();
  else if (!strcmp(text, "H")) {
    if (const auto* header = opticalHeader(measurementMode)) {
      replyLine("%s", header);
      if (measurementMode >= 2) replyLine("Columns after red_counts are present once per new valid beat");
    } else replyLine("No telemetry fields in m0");
  } else if (!strcmp(text, "i")) printInfo();
  else if (!strcmp(text, "s")) printProfile(currentProfile());
  else if (!strcmp(text, "P")) {
    if (!afe44xx_running || !sampleFresh(millis())) replyLine("Optical sample %s", haveSample ? "stale" : "unavailable");
    else replyLine("%lu,%ld,%ld,%ld,%ld,%ld,%ld", (unsigned long)sampleTimestampUs, long(irValue), long(redValue),
                   long(irAmbientValue), long(redAmbientValue), long(irRawValue), long(redRawValue));
  } else if (!strcmp(text, "Ps")) {
    const bool saved = savePreferencesProfile();
    actionReply(saved, "%s", saved ? "Saved verified profile" : "Profile save failed");
  } else if (!strcmp(text, "Pl") || !strcmp(text, "Pd")) {
    AfeProfile profile{};
    const auto result = readPreferencesProfile(profile);
    if (result == ProfileRead::Missing || result == ProfileRead::Invalid)
      replyLine("%s saved profile", result == ProfileRead::Missing ? "No" : "Invalid or unsupported");
    else if (text[1] == 'l') {
      const bool ok = applyProfile(profile);
      actionReply(ok, "%s", ok ? "Profile applied" : "Profile apply failed. See i.");
    }
    else {
      replyLine("%s", result == ProfileRead::Legacy ? "Migrated schema 1 profile in RAM" : "Saved schema 2 profile");
      printProfile(profile);
    }
  } else if (!strcmp(text, "Pr")) {
    const bool ok = applyProfile(factoryProfile);
    actionReply(ok, "%s", ok ? "Factory settings applied in RAM" : "Factory settings apply failed");
  } else if (!strcmp(text, "Pc")) {
    const bool ok = clearPreferencesProfile();
    actionReply(ok, "%s", ok ? "Saved settings cleared" : "Clear failed");
  }
  else if (!strcmp(text, "(")) {
    captureSettings(afe44xx_snapshot);
    afe44xx_snapshot_valid = true;
    replyLine("Optical settings saved in RAM");
  } else if (!strcmp(text, ")")) {
    replyLine("%s", !afe44xx_snapshot_valid ? "No optical snapshot" :
              applyOptical(afe44xx_snapshot) ? "Optical settings restored" : "Restore failed");
  } else if (!strcmp(text, "m")) {
    const char* const names[] = {"Off", "Optical", "Optical + AC/DC", "Optical + AC/DC + interval"};
    replyLine("m%u (%s)", measurementMode, names[measurementMode]);
  }
  else if (text[0] == 'm') {
    if (!parseInt(text + 1, 0, kLastMeasurementMode, value)) replyLine("Use m0-m3");
    else {
      if (measurementMode >= 2 && value < 2) {
        pulse.reset();
        usbBeatPending = bleBeatPending = false;
      }
      measurementMode = value;
      if (!value) { acquisitionRequested = false; stopAcquisition(); }
      else { acquisitionRequested = true; startAcquisition(); }
      replyLine("m%u | %s", measurementMode, !value ? "Off" : afe44xx_running ? "running" : "AFE unavailable");
    }
  } else if (!strcmp(text, "A")) replyLine("A%u", autostart);
  else if (!strcmp(text, "A0") || !strcmp(text, "A1")) {
    autostart = text[1] == '1';
    replyLine("A%u", autostart);
  } else if ((!strcmp(text, ".") && afe44xx_running) || !strcmp(text, "<")) {
    acquisitionRequested = false;
    stopAcquisition();
    actionReply(true, "Acquisition paused");
  } else if (!strcmp(text, ".") || !strcmp(text, ">")) {
    if (!measurementMode) replyLine("Select m1, m2 or m3 first");
    else {
      acquisitionRequested = true;
      if (!afeReady) afeReady = configureAfe();
      const bool ok = startAcquisition();
      actionReply(ok, "%s", ok ? "Acquisition running" : "AFE start failed. See i.");
    }
  } else if (!strcmp(text, "z")) {
    if (!data_output_mask) data_output_mask = DATA_OUT_ALL;
    data_reporting = !data_reporting;
    printDataOutputSettings();
  } else if (text[0] == 'z' && text[1] && !text[2] && strchr("SsBbAa", text[1])) {
    const uint8_t links = strchr("Ss", text[1]) ? DATA_OUT_SERIAL : strchr("Bb", text[1]) ? DATA_OUT_BLE : DATA_OUT_ALL;
    if (isupper(text[1])) { data_output_mask |= links; data_reporting = true; }
    else { data_output_mask &= ~links; if (!data_output_mask) data_reporting = false; }
    printDataOutputSettings();
  } else if (!strcmp(text, "l")) replyLine("l%d", logGetLevel());
  else if (text[0] == 'l') {
    if (parseInt(text + 1, 0, 5, value)) { logSetLevel(value); replyLine("l%ld", value); }
    else replyLine("Use l0-l5");
  } else if (!strcmp(text, "O") || !strcmp(text, "o") || startsWith(text, "Oc")) {
    if (text[1] == 'c' && text[2] && !parseInt(text + 2, 0, 255, value)) { replyLine("Use Oc0-Oc255"); return; }
    if (text[1] == 'c' && text[2]) panelContrast = value;
    else if (!text[1]) oledEnabled = text[0] == 'O';
    configureAfePanel(panelHz, oledEnabled, panelContrast);
    replyLine("OLED %s, contrast %u", oledEnabled ? "requested on" : "requested off", panelContrast);
  } else if (!strcmp(text, "a")) replyLine("%s", applySettings(afe44xx_running) ? "Settings applied" : "AFE apply failed");
  else if (!strcmp(text, "w")) {
    acquisitionRequested = false;
    stopAcquisition();
    afe44xx.reset();
    replyLine("%s", applySettings(false) ? "AFE reset and paused" : "AFE reset failed");
  } else if (!strcmp(text, "r") || !strcmp(text, "p")) {
    const uint8_t last = text[0] == 'p' ? PRPCOUNT : DIAG;
    const bool run = afe44xx_running;
    stopAcquisition();
    for (uint8_t reg = 0x01; reg <= last; ++reg)
      replyLine("0x%02x 0x%06lx", reg, (unsigned long)readAfeRegister(reg));
    if (run) startAcquisition();
  } else if (!strcmp(text, "t") || !strcmp(text, "h")) {
    const bool run = afe44xx_running;
    stopAcquisition();
    afe44xx.readDiag(afe44xx_diag_status);
    replyLine("Diagnostic register 0x%06lx", (unsigned long)afe44xx_diag_status);
    if (run) startAcquisition();
    if (text[0] == 'h') replyLine("SPI timing readback %s",
        readAfeRegister(PRPCOUNT) == uint32_t(afe44xx_factor * 8000.0) - 1 ? "PASS" : "FAIL");
  } else if (!strcmp(text, "c")) {
    sample_count = rateCount = missedEdges = interruptedReads = maxReadUs = maxReadGapUs = 0;
    rateWindowUs = micros();
    replyLine("Sample counters reset");
  } else if (!strcmp(text, "x")) {
    actionReply(true, "Rebooting");
    scheduleAction(PendingAction::Reboot, active_command_source);
  } else if (!handleLink(text) && !handleOptical(text)) replyLine("Unknown command. See ?");
}

void serviceCommand(Stream& input, LineReader<128>& reader, CommandSource source) {
  using Result = LineReader<128>::Result;
  char text[128];
  const auto result = reader.pollResult(input, text, sizeof text, 64);
  if (result == Result::Pending) return;
  active_command_source = source;
  reply.reset();
  if (result == Result::Rejected) replyLine("Invalid or oversized command");
  else {
    char* first = text;
    while (*first == ' ' || *first == '\t') ++first;
    char* end = first + strlen(first);
    while (end > first && (end[-1] == ' ' || end[-1] == '\t')) {
      --end;
      *end = '\0';
    }
    if (*first) command(first);
  }
  if (source == CommandSource::Ble) {
    if (!reply.enqueue(ble_output_buff)) ++bleReplyLoss;
  } else if (!reply.enqueue(serial_output_buff)) ++usbReplyLoss;
}

void updatePanel(uint32_t now) {
  const auto scan = afePanelStatus();
  const bool validBattery = scan.fresh && scan.voltage > 2.5f;
  const bool low = validBattery && scan.percent < BATTERY_LOW_PERCENT;
  static bool warned = false;
  if (low && !warned) LOGW("Low battery: %.0f%%", scan.percent);
  warned = low;

  AfePanelView view{};
  view.batteryPage = batteryPage;
  const bool sleepPrompt = pendingAction == PendingAction::Sleep ||
      (!buttonIgnoreRelease && buttonState == LOW && now - buttonPressedMs >= BUTTON_LONG_PRESS_MS);
  if (sleepPrompt) {
    view.batteryPage = false;
    snprintf(view.lines[0], sizeof view.lines[0], "%s", buttonState == LOW ? "Release button" : "Going to sleep");
    snprintf(view.lines[1], sizeof view.lines[1], "%s", buttonState == LOW ? "to go to sleep" : "Press button to wake");
  } else {
    const bool fresh = sampleFresh(now);
    const char* run = !measurementMode ? "OFF" : !afeReady ? "ERR" :
        !afe44xx_running ? acquisitionRequested ? "ERR" : "PAUSE" : fresh ? "RUN" : haveSample ? "STALE" :
        now - startMs > 1000 ? "ERR" : "WAIT";
    const char mode[] = {'m', char('0' + measurementMode), '\0'};
    MediBrickPanel::statusHeader(view.lines[0], mode, run, validBattery, scan.percent);
    MediBrickPanel::statusLinks(view.lines[1], usbReady,
        !ble_on ? "OFF" : ble.isSubscribed() ? "LINK" : ble.isConnected() ? "CONN" : "ADV");
    snprintf(view.lines[2], sizeof view.lines[2], "AFE %s", afeReady ? run : "ERR");
    if (low) snprintf(view.lines[3], sizeof view.lines[3], "LOW BAT");
    else if (fresh) snprintf(view.lines[3], sizeof view.lines[3], "IR %ld R %ld", long(irValue), long(redValue));
  }
  setAfePanelView(view);
}

void serviceButton(uint32_t now) {
  const int reading = digitalRead(BUTTON_PIN);
  if (reading != buttonRaw) { buttonRaw = reading; buttonChangedMs = now; }
  if (buttonState == buttonRaw || now - buttonChangedMs < BUTTON_DEBOUNCE_MS) return;
  buttonState = buttonRaw;
  if (buttonState == LOW) { buttonPressedMs = now; return; }
  if (buttonIgnoreRelease) { buttonIgnoreRelease = false; return; }
  if (now - buttonPressedMs >= BUTTON_LONG_PRESS_MS) scheduleAction(PendingAction::Sleep, CommandSource::UsbSerial);
  else batteryPage = !batteryPage;
  updatePanel(now);
}

bool holdLow(int pin) {
  digitalWrite(pin, LOW);
  return gpio_hold_en(static_cast<gpio_num_t>(pin)) == ESP_OK;
}

void finishSleep(const AfePanelStatus& panel) {
  priorSleepAttempted = true;
  priorOledOff = panel.stopped && panel.sleepAcknowledged;
  priorBusClosed = panel.stopped && panel.busClosed;
  digitalWrite(PWDN_PIN, LOW);
  priorAfeHeld = holdLow(PWDN_PIN);
  if (priorBusClosed) {
    pinMode(SDA, INPUT);
    pinMode(SCL, INPUT);
#ifdef PIN_I2C_POWER
    holdLow(PIN_I2C_POWER);
#endif
  }
#ifdef NEOPIXEL_POWER
  holdLow(NEOPIXEL_POWER);
#endif
  gpio_deep_sleep_hold_en();
  esp_deep_sleep_start();
}

bool armButtonWake() {
  const auto pin = static_cast<gpio_num_t>(BUTTON_PIN);
  if (digitalRead(BUTTON_PIN) == LOW || rtc_gpio_init(pin) != ESP_OK) return false;
  if (rtc_gpio_set_direction(pin, RTC_GPIO_MODE_INPUT_ONLY) == ESP_OK &&
      rtc_gpio_pulldown_dis(pin) == ESP_OK && rtc_gpio_pullup_en(pin) == ESP_OK &&
      esp_sleep_enable_ext0_wakeup(pin, 0) == ESP_OK) return true;
  rtc_gpio_deinit(pin);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  return false;
}

// Drain the issuing link before changing BLE or shutting down. Cap waits so
// an absent or backpressured host cannot prevent the transition indefinitely.
void serviceAction(uint32_t now) {
  if (pendingAction == PendingAction::None) return;
  if (!actionStarted) {
    const bool pendingReply = actionSource == CommandSource::Ble ?
        ble_output_buff.available() || (ble_on && ble.getTxUsed()) :
        usbReady && serial_output_buff.available();
    if (pendingReply && now - actionMs < 225) return;
    if (pendingAction == PendingAction::Sleep && !armButtonWake()) {
      pendingAction = PendingAction::None;
      LOGW("Sleep canceled: wake input active or setup failed");
      return;
    }
    if (ble_on && ble.isConnected()) {
      bleClosingPeer = true;
      ble.disconnectClient();
    }
    if (pendingAction == PendingAction::Sleep || pendingAction == PendingAction::Reboot) {
      resumeAcquisition = afe44xx_running;
      resumeReporting = data_reporting;
      resumeBle = ble_on;
      data_reporting = false;
      stopAcquisition();
      stopAfePanel();
    }
    actionStarted = true;
    actionMs = now;
  }
  if (ble_on && ble.isConnected() && now - actionMs < 250) return;
  if (ble_on) {
    ble.end();
    ble_on = bleClosingPeer = false;
    ble_lr.reset();
    ble_output_buff.clear();
  }
  if (pendingAction == PendingAction::RestartBle) bleStart();
  else if (pendingAction == PendingAction::Sleep || pendingAction == PendingAction::Reboot) {
    const auto panel = afePanelStatus();
    if (!panel.stopped && now - actionMs < 500) return;
    if (pendingAction == PendingAction::Sleep) {
      if (rtc_gpio_get_level(static_cast<gpio_num_t>(BUTTON_PIN)) != 0) finishSleep(panel);
      esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
      rtc_gpio_deinit(static_cast<gpio_num_t>(BUTTON_PIN));
      pinMode(BUTTON_PIN, INPUT_PULLUP);
      buttonRaw = buttonState = digitalRead(BUTTON_PIN);
      buttonIgnoreRelease = buttonState == LOW;
      buttonChangedMs = now;
      if (panel.stopped && panelWorkerStarted) panelWorkerStarted = startAfePanel();
      if (resumeAcquisition) startAcquisition();
      data_reporting = resumeReporting;
      if (resumeBle) bleStart();
      LOGW("Sleep canceled: wake button pressed during shutdown");
    } else {
      digitalWrite(PWDN_PIN, LOW);
      ESP.restart();
    }
  }
  pendingAction = PendingAction::None;
}

void setup() {
  Serial.begin(BAUDRATE);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  #if ARDUINO_USB_MODE == 1
  Serial.setTxTimeoutMs(0);
  #else
  USB.onEvent(ARDUINO_USB_STARTED_EVENT, [](void*, esp_event_base_t, int32_t, void*) { ++usbMounts; });
  #endif
#endif
  logSetLevel(LOG_LEVEL);
  logSetOutput(diagnostics);

  wakeCause = esp_sleep_get_wakeup_cause();
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis(static_cast<gpio_num_t>(PWDN_PIN));
#ifdef PIN_I2C_POWER
  gpio_hold_dis(static_cast<gpio_num_t>(PIN_I2C_POWER));
  pinMode(PIN_I2C_POWER, OUTPUT);
  digitalWrite(PIN_I2C_POWER, HIGH);
  delay(5);
#endif
#ifdef NEOPIXEL_POWER
  gpio_hold_dis(static_cast<gpio_num_t>(NEOPIXEL_POWER));
  pinMode(NEOPIXEL_POWER, OUTPUT);
  digitalWrite(NEOPIXEL_POWER, LOW);
#endif
  rtc_gpio_deinit(static_cast<gpio_num_t>(BUTTON_PIN));
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  buttonRaw = buttonState = digitalRead(BUTTON_PIN);
  buttonIgnoreRelease = buttonState == LOW;
  pinMode(RESET_PIN, OUTPUT);
  digitalWrite(RESET_PIN, HIGH);
  pinMode(PDALARM_PIN, INPUT);
  pinMode(LEDALARM_PIN, INPUT);
  pinMode(DIAGEND_PIN, INPUT);

  factoryProfile = currentProfile();
  AfeProfile profile{};
  const auto input = readPreferencesProfile(profile);
  loadedProfile = input == ProfileRead::Legacy || input == ProfileRead::Current;
  if (loadedProfile) useProfile(profile);
  configureAfePanel(panelHz, oledEnabled, panelContrast);
  panelWorkerStarted = startAfePanel();

  afe44xx.begin();
  afe44xx.reset();
  afeReady = configureAfe();
  if (!afeReady && loadedProfile) {
    // Preserve working peripheral settings while restoring the AFE defaults.
    restoreSettings(factoryProfile.afe);
    afe44xx.reset();
    afeReady = configureAfe();
    bootAfeDefaults = afeReady;
  }
  bootAfeReady = afeReady;
  acquisitionRequested = autostart && measurementMode;
  if (acquisitionRequested && afeReady) startAcquisition();

  ble.setDiagnosticOutput(bleDiagnostics);
  ble.setOnClientConnect([](const std::string&) { ++bleEvents; });
  ble.setOnClientDisconnect([](const std::string&, uint16_t) {
    staleBleBytes = ble.getRxUsed();
    ++bleDisconnects;
    ++bleEvents;
  });
  ble.setOnSubscribeChanged([](bool subscribed) {
    if (!subscribed) staleBleBytes = ble.getRxUsed();
    ++bleEvents;
  });
  bleBootRequested = ble_en;
  if (ble_en) bleStart();
  bootBleReady = ble_on;
  LOGI("MediBrick AFE44XX %s ready. Type ? for help.", FIRMWARE_VERSION);
}

void loop() {
  acquire();
  const uint32_t now = millis();
  ++loopCount;
  if (now - loopSampleMs >= 1000) {
    loopsPerSecond = uint64_t(loopCount) * 1000 / (now - loopSampleMs);
    loopCount = 0;
    loopSampleMs = now;
  }
  serviceUsb(now);
  serviceBle(now);
  if (pendingAction == PendingAction::None) serviceButton(now);
  if (pendingAction == PendingAction::None) {
    if (usbReady) serviceCommand(Serial, serial_lr, CommandSource::UsbSerial);
    if (pendingAction == PendingAction::None && ble_on && !bleClosingPeer && ble.isSubscribed() &&
        handledBleEvents == bleEvents.load()) serviceCommand(ble, ble_lr, CommandSource::Ble);
  }
  if (usbReady) {
    diagnostics.drain(serial_output_buff);
    bleDiagnostics.drain(serial_output_buff);
  }
  drainOutput();
  if (now - lastPanelViewMs >= 200) {
    lastPanelViewMs = now;
    updatePanel(now);
  }
  serviceAction(now);
  if (!afe44xx_running && !usbReady && (!ble_on || !ble.isSubscribed())) vTaskDelay(1);
}
