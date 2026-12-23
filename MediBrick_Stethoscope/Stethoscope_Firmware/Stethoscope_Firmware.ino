/*
  MediBrick Stethoscope + Blood Pressure
  ESP32-S3 Feather

  Commands are typed as lines (Enter), ? shows the help screen.
  Design and implementation steps: see Design.md.

  Default boot mode: BOTH

  I2S uses the ESP-IDF 5 standard mode driver (driver/i2s_std.h), the legacy driver/i2s.h is not used any more.

Urs Utzinger, 2026
Anthropic Claude assisted development
*/

// Optimization level of this sketch. The ESP32 Arduino core builds with -Os (smallest code); -O2 inlines more and runs
// faster, which the audio task needs. The line applies to all functions defined below it in this file (not to the core
// and not to libraries). Remove it to go back to -Os.
#pragma GCC optimize ("O2")

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <MPR.h>                                // UUtzinger_MPR, github.com/uutzinger/Arduino_MPR
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <driver/i2s_std.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <AudioBoard.h>
#include <SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library.h>
#include <Preferences.h>
#include <math.h>
#include <cerrno>
#include <cstdarg>
#include <atomic>
#include <type_traits>
#include <BLESerial.h>
#include <logger.h>
#include <Linereader.h>
#include <RingBuffer.h>

#define APP_VERSION 1.6
#define BAUDRATE 500000                        // baud rate of the USB serial port (ignored by native USB)
#define BLE_NAME "MediBrickStethoscope"        // default BLE device name
constexpr size_t BLE_NAME_MAX = 21;
constexpr size_t STORED_BLE_NAME_MAX = 24;
static_assert(sizeof(BLE_NAME) - 1 <= BLE_NAME_MAX, "Factory BLE name must fit the scan response");
constexpr uint8_t OLED_DEFAULT_CONTRAST = 0x8F; // SSD1306 default for a 128x32 panel
#define BLE_MODE_DEFAULT 3                     // 0 Fast, 1 LowPower, 2 LongRange, 3 Balanced (same order as the library's Mode enum)
#define BLE_PWR_AUTO 127                       // BLE transmit power: the default of the BLE mode
#define BLE_PWR_MIN (-24)                      // dBm
#define BLE_PWR_MAX 9                          // dBm
#define BLE_STALL_MS 5000                      // Pending BLE output without notification progress for this long is stalled
#define PREF_NAMESPACE "mb-stetho"
#define OUT_BUFFER_SIZE 16384                  // bytes of data lines waiting for one link (power of 2)
#define OUT_CHUNK_BYTES   128                  // bytes moved from the output buffer to a link in one step

// Data outputs, bit mask in the settings
#define DATA_OUT_USB  0x01                     // send data over USB serial
#define DATA_OUT_BLE  0x02                     // send data over BLE serial
#define DATA_OUT_ALL  (DATA_OUT_USB | DATA_OUT_BLE)
constexpr uint8_t TELEMETRY_LINKS[] = {DATA_OUT_USB, DATA_OUT_BLE};
constexpr uint32_t DEFAULT_USB_PAYLOAD_BPS = 200000;
constexpr uint32_t DEFAULT_BLE_PAYLOAD_BPS = 30000;
constexpr uint32_t MIN_PAYLOAD_BPS = 500;
constexpr uint32_t MAX_PAYLOAD_BPS = 4000000;
#define AUDIO_TASK_STACK 8192                  // bytes
#define AUDIO_TASK_PRIORITY 5                  // above the Arduino loop task (1), the task mostly waits for the I2S DMA
#define AUDIO_TASK_CORE     1
char line[128];                                // data output line (pressure only mode)

// ===================== APP MODES =====================
#define APP_MODE_PRESSURE                  1
#define APP_MODE_STETHOSCOPE               2
#define APP_MODE_BOTH                      3
#define APP_MODE_OFF                       0   // audio and pressure off, battery, display, button and commands stay on
#define APP_MODE_UNAVAILABLE              -1   // requested subsystem could not be started

volatile int appMode = APP_MODE_BOTH;   // active mode (can differ from settings.mode if a subsystem is missing)
bool measurement_running = false;       // start / stop, audio and pressure only run while true

// ===================== PIN MAP =====================

// Define I2C pins for ESP32-S3 Feather if not predefined
#ifndef SDA
  #define SDA 3
#endif
#ifndef SCL
  #define SCL 4
#endif

static const gpio_num_t MY_BUTTON = GPIO_NUM_12; // Feather 12, Thing+ 9 active LOW

static const int MY_MPRLS_EOC  =          10; // Feather D10
static const int MY_MPRLS_RST  =          11; // Feather D11

static const int MY_I2S_MCLK   =          14; // Feather 14,   A4, Thing+ 13 Master Clock
static const int MY_I2S_BCLK   =          36; // Feather 36,  SCK, Thing+ 18 Bit Clock
static const int MY_I2S_LRCLK  =           8; // Feather  8,   A5, Thing+ 35 Left/Right Clock / Word Select
// I2S data pins as on the PCB (Assembly.md, KiCad netlist), named from the ESP32 point of view:
// J2 pad "DIN" (7) is the codec DSDIN input, it must be wired to the Feather MOSI pin, the ESP32 transmits on it.
// J2 pad "DOUT" (5) is the codec ASDOUT output, it must be wired to the Feather MISO pin, the ESP32 receives on it.
static const int MY_I2S_DATA_TX =         35; // Feather 35, MOSI, Thing+ 23: ESP32 data out -> pad DIN  -> ES8388 DSDIN (DAC, playback)
static const int MY_I2S_DATA_RX =         37; // Feather 37, MISO, Thing+ 19: ESP32 data in  <- pad DOUT <- ES8388 ASDOUT (ADC, microphone)

static const int MY_I2C_SDA    =         SDA;
static const int MY_I2C_SCL    =         SCL;

// ===================== I2C Settings =====================

// Default for the shared bus, including boards with filters on SDA and SCL.
constexpr uint32_t I2C_DEFAULT_HZ = 100000;
constexpr uint32_t I2C_FAST_HZ = 400000;
// I2C clock stretch limit
// Default 50ms
// Long 200ms
static const int MY_I2CCLOCKSTRETCH =     50;
constexpr uint16_t I2C_RECOVERY_PROBE_TIMEOUT_MS = 3;

static const int MY_ES8388ADDR =        0x10; // Address of ES8388 I2C port

#define STR_HELPER(x) #x
#define STR(x) STR_HELPER(x)

// ===================== OLED =====================
#define OLED_SCREEN_WIDTH                128
#define OLED_SCREEN_HEIGHT                32
#define OLED_RESET                        -1
#define OLED_ADDR                       0x3C
#define OLED_INTERVAL_MS                 200
#ifndef STETHOSCOPE_BOOT_PAUSE_MS
#define STETHOSCOPE_BOOT_PAUSE_MS            0
#endif
constexpr uint32_t OLED_RETRY_MS = 5000;
constexpr uint16_t OLED_I2C_TIMEOUT_MS = 3;
constexpr size_t OLED_CHUNK_BYTES = 12;
constexpr size_t OLED_FRAME_BYTES = OLED_SCREEN_WIDTH * (OLED_SCREEN_HEIGHT / 8);
constexpr uint32_t OLED_SLEEP_NOTICE_MS = 180;
#define BATTERY_INTERVAL_MS             5000
#define BATTERY_LOW_PERCENT             10.0f       // warning on the status screen below this level
constexpr float BATTERY_SHUTDOWN_VOLT = 3.30f;
constexpr float BATTERY_RESTART_VOLT = 3.50f;
constexpr uint32_t BATTERY_SHUTDOWN_HOLD_MS = 20000;
constexpr uint32_t BATTERY_SAMPLE_MAX_GAP_MS = BATTERY_INTERVAL_MS + 1000;
constexpr uint32_t GAUGE_WAKE_SAMPLE_MS = 1100;
constexpr uint32_t GAUGE_RETRY_MS = 5000;
constexpr uint16_t GAUGE_I2C_TIMEOUT_MS = 2;
// Set only for a board with a wired, logic-level, active-high VBUS sense input.
#ifndef STETHOSCOPE_VBUS_SENSE_PIN
#define STETHOSCOPE_VBUS_SENSE_PIN -1
#endif
constexpr int VBUS_SENSE_PIN = STETHOSCOPE_VBUS_SENSE_PIN;
#define BUTTON_DEBOUNCE_US            50000UL
#define BUTTON_LONG_PRESS_US        2000000UL       // hold the button this long and release it to go to sleep
#define AUTO_SHUTOFF_MS            16200000UL       // 4.5 hours
#define BAT_X 0                                     // battery screen: battery icon and charge boxes
#define BAT_Y 16
#define BAT_W 64
#define BAT_H 16
#define BAT_FULL (BAT_W - 9)
#define BAT_THICK 10
#define CHRG_X 1
#define CHRG_Y 1

class SharedBusOLED : public Adafruit_SSD1306 {
 public:
  using Adafruit_SSD1306::Adafruit_SSD1306;

  bool beginOnSharedBus(uint32_t clockHz) {
    // SSD1306::begin sets the clock for its transfers and restores it afterward.
    wireClk = restoreClk = clockHz;
    return begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, false, false);
  }
};

SharedBusOLED display(OLED_SCREEN_WIDTH, OLED_SCREEN_HEIGHT, &Wire, OLED_RESET);

// ===================== PRESSURE SENSOR DECLARATIONS =====================
// The MPR driver converts in the background (EOC interrupt, or status polling if EOC is not wired), drops bad readings,
// and recovers by itself (retry, RST pulse, restart of the I2C bus). The main loop calls mpr.update() and takes the
// good readings, with the time they were taken, from the driver's buffer.
// The reading rate is a setting (Qr, saved with Ps). The sensor converts in about 3 to 6 ms, so the driver can do about
// 160 readings per second back to back; the limit here is the 32 reading buffer of the driver and the shared I2C bus.
#define PRESSURE_CHECK_MS    1000        // how often the error counters of the driver are looked at
#define PRESSURE_REPORT_MS   5000        // an error that lasts is reported again after this time
#define PZERO_SAMPLES          25        // readings averaged for the zero
#define PZERO_INTERVAL_US   20000UL      // time between those readings (50 per second): the zero takes half a second
#define PZERO_STD_MAX_MMHG     2.0f      // zero rejected if the readings scatter more than this (cuff moving or pressurized)
#define PZERO_BAND_DIV         50        // zero rejected if farther than 1/50 of the span (about 6 mmHg) from the nominal zero

// MPRLS0300YG: 0 to 300 mmHg gauge, transfer function B (2.5 % to 22.5 % of 2^24 counts). The driver returns mmHg:
// mmHg = (counts - zero) * 300 / (maxCounts - minCounts) * (1 / p_cal), the calibration factor is given to the driver.
MPRBuffer<32> mpr(MprRange::R_0300YG, MprTransfer::B, MprUnit::MMHG, MPR_I2C_ADDRESS, MY_MPRLS_EOC, MY_MPRLS_RST);

struct PressureTelemetry {
  float mmHg = 0.0f;
  uint32_t sequence = 0;
  uint32_t sampleUs = 0;
  bool valid = false;
};
PressureTelemetry pressureTelemetry;
portMUX_TYPE pressureTelemetryLock = portMUX_INITIALIZER_UNLOCKED;

struct FrameDecimator {
  uint16_t factor = 1;
  int phase = 0;

  int firstDue(uint16_t requestedFactor, bool active, int frames) {
    if (!active || requestedFactor != factor) phase = 0;
    factor = requestedFactor;
    if (!active) return frames;
    const int first = factor - phase - 1;
    phase = (phase + frames) % factor;
    return first;
  }
};
FrameDecimator pressureLinkDecimators[2];
uint32_t      pressureCounts       =       0;   // last sensor reading in counts
uint32_t      pressurePrevUs       =       0;   // time of the previous reading (driver time stamp), for the low-pass
float         pressureFiltered     =    0.0f;   // state of the pressure low-pass
bool          pressureFilterValid  =   false;   // the low-pass state holds a reading (it is started with the first reading)
uint16_t      pressureDecimCount   =       0;   // readings since the last pressure output value
bool          pressureInitialized  =   false;
uint8_t       pressureRateRunning  =   0;       // readings per second the driver was started with (a change of Qr restarts it)
bool          pressureRunning      =   false;   // the driver is converting (measuring, and the mode includes pressure)
bool          pressureZeroOk       =   false;   // a zero was measured and passed the checks (otherwise the nominal zero is used)
// Error reporting, same idea as the ES8388: events are logged, the counters are shown by the i command
MprStats      pressureStatsPrev    = {};        // driver counters at the last check
uint32_t      pressureCheckMs      =       0;
uint32_t      pressureReportMs     =       0;
uint32_t      pressureEpisodeBad   =       0;   // bad readings since the error appeared
bool          pressureErrActive    =   false;   // errors or warnings were counted in the last check
unsigned long awakeStartMs         =       0;


// ===================== ES8388 / I2S =====================
#define I2S_PORT                   I2S_NUM_0
// Sample rate: 1, 2, 4, 8, 16, 32 or 48 kHz, set with the R command (settings.fs_khz) = the effective rate fs of the
// processing. The codec runs in single speed mode with MCLK = 256 * fs, so a rate change needs no codec register change,
// only the I2S clock. The codec/I2S rate hw is at least 8 kHz: R1, R2 and R4 run the codec at 8 kHz and the audio task
// keeps every D-th frame (D = hw / fs = 8, 4, 2), see "INPUT DECIMATION" in the audio task.
#define FS_KHZ_DEFAULT                    16
#define HW_KHZ(fs_khz)  ((fs_khz) < 8 ? 8 : (fs_khz))   // codec and I2S rate in kHz for an effective rate
#define FS_KHZ_VALID(k) ((k) == 1 || (k) == 2 || (k) == 4 || (k) == 8 || (k) == 16 || (k) == 32 || (k) == 48)
#define AUDIO_DMA_BUF_LEN                128
#define AUDIO_DMA_BUF_COUNT                8
#define AUDIO_BLOCK_FRAMES               256
// CHANNELS2, CHANNELS9, CHANNELS16
#define AUDIO_NUM_CHANNELS         CHANNELS2
// BIT LENGTH_16BITS, BIT_LENGTH_18BITS
// BIT_LENGTH_20BITS, BIT_LENGTH_24BITS, BIT_LENGTH_32BITS
#define AUDIO_BIT_DEPTH    BIT_LENGTH_16BITS
// Input line (Line 1 / Line 2) and output line (Line 1 / Line 2) are selected at runtime (a, o commands)
#define ES8388_ADCCONTROL2_REG          0x0A   // ADC input select: 0x00 LIN1/RIN1, 0x50 LIN2/RIN2
#define ES8388_DACCONTROL3_REG          0x19
#define ES8388_DAC_MUTE_BIT             0x04
#define ES8388_DACPOWER_REG             0x04   // DAC and output power, bits 5/4/3/2 = LOUT1/ROUT1/LOUT2/ROUT2 (found on the board: the
                                                   // arduino-audio-driver enum names these the other way round)
#define ES8388_ADC_SEL_LINE1            0x00
#define ES8388_ADC_SEL_LINE2            0x50
#define ES8388_DAC_PWR_LINE1            0x30   // LOUT1 + ROUT1: line out jack J1
#define ES8388_DAC_PWR_LINE2            0x0C   // LOUT2 + ROUT2: headphone jack J3

// Output: regValue = vol/3  -> 34 discrete levels (reg 0..33), 1.5 dB per step
// Vol step of 3 = 1 register step = 1.5 dB
#define AUDIO_OUTPUT_VOLUME               80
#define AUDIO_OUTPUT_VOLUME_STEP           6
// 0 to 100, internally it will map to 9 discrete levels
// Vol:   0,   13,  25,   38,   50,   63,   75,   88, 100
// dB:    0,    3,   6,    9,   12,   15,   18,   21,  24
// Power: 1,    2,   4,    8,   16,   32,   64,  128, 256  (power-of-2 per 3 dB step)
// Stepping is index-based (1 step = 3 dB) via stepInputVolume()
#define AUDIO_INPUT_VOLUME                 0   // 0 dB: start low, raise with Gi while watching the input level in the i command

// I2S_DATA_BIT_WIDTH_16BIT, _24BIT, _32BIT
#define AUDIO_I2S_DATA_BITS                 I2S_DATA_BIT_WIDTH_16BIT
// Audio in the DMA buffers: AUDIO_DMA_BUF_COUNT buffers of AUDIO_DMA_BUF_LEN frames. Time they can hold in us:
#define AUDIO_DMA_DEPTH_US(fs) ((uint32_t)(1000000.0f * AUDIO_DMA_BUF_COUNT * AUDIO_DMA_BUF_LEN / (fs)))   // fs in Hz

// ===================== DSP SETTINGS =====================
// Valid cutoffs and tone frequencies follow the sample rate fs (in Hz, settings.fs_khz * 1000)
#define HP_CUTOFF_MIN_HZ                   1.0f              // high-pass: 1 Hz .. fs/8
#define HP_CUTOFF_MAX_HZ(fs)     ((fs) / 8.0f)
#define LP_CUTOFF_MIN_HZ(fs)     ((fs) / 160.0f)             // low-pass: fs/160 .. 0.45 fs
#define LP_CUTOFF_MAX_HZ(fs)     ((fs) * 0.45f)
#define HP_CUTOFF_DEFAULT_HZ              20.0f
#define LP_CUTOFF_DEFAULT_HZ            2000.0f
#define FILTER_STEP_FACTOR                 1.25f             // Fh+/Fh-/Fl+/Fl- multiply/divide the cutoff by this
#define SW_GAIN_MIN                        0.1f
#define SW_GAIN_MAX                       16.0f
#define SW_GAIN_DEFAULT                    1.0f
#define SW_GAIN_STEP_FACTOR                1.4142f           // Gs+/Gs- = 3 dB
#define NOISE_LEFT_SCALE_MIN               0.0f
#define NOISE_LEFT_SCALE_MAX               4.0f
#define NOISE_LEFT_SCALE_DEFAULT           1.0f
#define NC_BIAS_MAX                    32767.0f   // subtraction bias range in counts
#define P_RATE_MIN                         1      // pressure reading rate in readings per second (Qr)
#define P_RATE_MAX                       100
#define P_RATE_DEFAULT                    20      // 20 per second: 50 ms between readings
#define P_RATE_REC_MIN                    20      // recommended range for blood pressure: the cuff pulses are 1 to 3 Hz,
#define P_RATE_REC_MAX                    50      // below 20 the low-pass range gets small, above 50 only adds data
#define P_RATE_INTERVAL_US(r)   (1000000UL / (uint32_t)(r))   // time between two readings for the driver, start to start
#define P_LP_FC_MIN                        0.1f   // pressure low-pass cutoff range in Hz, the maximum follows the reading rate
#define P_LP_FC_MAX(rate)       (0.4f * (float)(rate))   // like the audio low-pass: 0.4 x the sample rate (8 Hz at 20 per second)
#define P_LP_FC_DEFAULT                    4.0f
#define P_CAL_MIN                          0.5f   // pressure calibration factor: mmHg = (reading - zero) / factor
#define P_CAL_MAX                          2.0f
#define P_CAL_DEFAULT                      0.9762f
#define P_DECIM_MAX                      255
#define AUDIO_FADE_MS                     20     // fade out / fade in time of the output around a change (clicks)
#define AUDIO_SETTLE_MS                  200     // output held at zero after a start or a change of the codec input (the input settles)
#define AUDIO_DECIMATION_MAX             255
#define SIM_TONE_L_HZ_DEFAULT            100.0f   // simulated input: left tone
#define SIM_TONE_R_HZ_DEFAULT            250.0f   // simulated input: right tone
#define SIM_TONE_HZ_MIN                    1.0f
#define SIM_TONE_HZ_MAX            100000.0f   // any frequency gives the correct (aliased) samples, the generator is periodic in f with period fs
#define SIM_TONE_ALIAS_HZ(fs)   ((fs) * 0.45f)   // above this the tone is removed by the alias filter (AA) or aliases (Aa)
#define SIM_AMP_MAX                    32767     // peak amplitude in counts
#define SIM_TONE_AMP_DEFAULT            3277     // -20 dBFS
#define SIM_NOISE_AMP_DEFAULT            328     // -40 dBFS peak
#define IN_SRC_LINE1                       1     // a1: the input source number is the number of the a command
#define IN_SRC_LINE2                       2     // a2
#define IN_SRC_TONES                       3     // a3: simulated left and right tone
#define IN_SRC_TONES_NOISE                 4     // a4: simulated tones plus white noise
#define AUDIO_DECIMATION_DEFAULT           4

// Routing as last written to the codec (0xFF: unknown, written at the next applyRouting)
uint8_t codec_adc_sel   = 0xFF;                 // ADCCONTROL2
uint8_t codec_dac_power = 0xFF;                 // DACPOWER

// I2S channels (standard mode, full duplex on one port), created in initI2SDriver()
i2s_chan_handle_t i2s_tx = nullptr;             // ESP32 -> codec DSDIN (playback)
i2s_chan_handle_t i2s_rx = nullptr;             // codec ASDOUT -> ESP32 (microphones)
uint8_t           i2s_fs_khz = 0;               // sample rate the I2S clock is running at (kHz)

// Audio task (reads I2S, processes, writes I2S, queues data lines) and its handshake with the main loop
TaskHandle_t      audio_task_handle  = nullptr;
volatile bool     audio_run_req      = false;   // main loop -> task: run (true) or idle (false)
volatile bool     audio_running      = false;   // task -> main loop: I2S is running
volatile bool     audio_task_exit    = false;   // main loop -> task: delete yourself
volatile uint32_t audio_blocks       = 0;       // processed blocks
volatile uint32_t audioFramesAccepted = 0;
volatile esp_err_t lastAudioReadError = ESP_OK, lastAudioWriteError = ESP_OK;
volatile uint32_t audio_read_errors  = 0;
volatile uint32_t audio_write_errors = 0;
volatile uint32_t audio_proc_us_max  = 0;       // longest processing time of a block
volatile int32_t  audio_peak_l       = 0;       // largest left input sample since the last i command (0..32768)
volatile int32_t  audio_peak_r       = 0;       // largest right input sample since the last i command
// Input noise statistics since the last i command (item 5): written by the audio task once per block, read and cleared
// by the i command, both inside noise_mux so that the count and the sums always belong together.
portMUX_TYPE      noise_mux          = portMUX_INITIALIZER_UNLOCKED;
uint32_t          noise_n            = 0;       // frames accumulated
int64_t           noise_sum[2]       = {0, 0};  // sum of the samples, left and right
int64_t           noise_sumsq[2]     = {0, 0};  // sum of the squares (32768^2 * 256 does not fit in 32 bit)
volatile uint32_t audio_clip_in      = 0;       // input frames with a sample at full scale since the last i command
volatile float    audio_fade_target  = 0.0f;     // main loop -> task: output gain to fade to (0 silent, 1 full)
volatile float    audio_fade_level   = 0.0f;     // task -> main loop: output gain now
volatile bool     audio_resettle     = false;    // main loop -> task: hold the output at zero for audio_settle_ms, then fade in
volatile uint16_t audio_settle_ms    = 0;
uint8_t           applied_in_src     = 0xFF;     // input source and subtraction mode the output was last faded for (0xFF: unknown)
uint8_t           applied_nc_mode    = 0xFF;
volatile uint32_t audio_clip_out     = 0;       // output samples limited to 16 bit (clipped) since the last i command
volatile uint32_t audio_gap_us_max   = 0;       // longest time between two blocks, the DMA buffer holds AUDIO_DMA_BUF_LEN * AUDIO_DMA_BUF_COUNT frames
volatile uint32_t usb_lines_dropped  = 0;       // data lines lost because the USB buffer was full
volatile uint32_t ble_lines_dropped  = 0;       // data lines lost because the BLE buffer was full
uint32_t          usb_bytes_sent     = 0;       // bytes written to the USB link since boot (main loop only)
uint32_t          ble_bytes_sent     = 0;       // bytes accepted by BLESerial since boot (main loop only)
uint32_t          ble_stall_disconnects = 0;
std::atomic<bool> ble_subscribed{false};         // foreground has cleared stale state and enabled this subscription
using OutputQueue = RingBuffer<char, OUT_BUFFER_SIZE>;
OutputQueue usb_out_buff;
OutputQueue ble_out_buff;
portMUX_TYPE outputProducerLock = portMUX_INITIALIZER_UNLOCKED;
constexpr size_t REPLY_BYTES = 8192;
constexpr int REPLY_QUERY = -1;
constexpr size_t COMMAND_BYTES_PER_PASS = 64;
constexpr size_t OUTPUT_BYTES_PER_PASS = 512;
constexpr uint32_t REPLY_DRAIN_MS = 1000;
constexpr uint32_t BLE_PEER_CLOSE_MS = 1500;
constexpr uint32_t BLE_PEER_RETRY_MS = 250;
constexpr uint32_t BUTTON_RELEASE_WAIT_MS = 1500;
constexpr uint32_t SLEEP_RETRY_MS = 5000;
constexpr uint32_t USB_DISCONNECT_MS = 100;
uint32_t replyDrops = 0;
std::atomic<uint32_t> bleSessionChanges{0};
uint32_t blePeerDisconnects = 0;                 // guarded by outputProducerLock
uint32_t handledBleSessionChanges = 0;
uint32_t handledBlePeerDisconnects = 0;
bool bleSessionWrote = false;
bool blePeerClosing = false;
uint32_t blePeerCloseAtMs = 0;
uint32_t blePeerAttemptMs = 0;
bool blePeerCloseTimedOut = false;
const char *bleLastRecoveryError = nullptr;
bool bootLoadedProfile = false;
bool bootAudioReady = false;
bool bootPressureReady = false;
bool bootGaugeReady = false;
bool bootOledDetected = false;
bool bootBleReady = false;

bool audioInitialized    =             false;
bool codecPinsConfigured =             false;

float hpAlpha            =                 0.0f;
float lpAlpha            =                 0.0f;

// Alias filter (AA): two biquad stages, b2 = b0. Coefficients for the codec rate hw, calculated in updateFilterCoefficients().
struct AaCoef { float b0[2], b1[2], a1[2], a2[2]; };
AaCoef aaCoef = {{0, 0}, {0, 0}, {0, 0}, {0, 0}};
float  aaState[2][2][2];                         // [channel][stage][z1, z2] (transposed direct form II)

struct ChannelFilterState {
  float hpXPrev;
  float hpYPrev;
  float lp1State;
  float lp2State;
};

ChannelFilterState leftFilterState  = {0.0f, 0.0f, 0.0f, 0.0f};
ChannelFilterState rightFilterState = {0.0f, 0.0f, 0.0f, 0.0f};

bool batteryGaugeInitialized =           false;
bool batteryGaugeSettling = false;
bool batteryFaultActive = false;
uint32_t batteryGaugeAttemptMs = 0;
uint32_t batteryGaugeReadyMs = 0;
uint32_t batteryGaugeFailures = 0;
const char *batteryLastFailure = nullptr;
uint8_t batteryLastFailedRegister = 0;
int batteryLastError = 0;
RTC_DATA_ATTR bool lowBatteryWakeLock = false;
bool batteryStartupBlocked = false;
bool batterySampleValid = false;
uint32_t batterySampleMs = 0;
uint32_t batterySampleErrors = 0;
bool batteryLowTracking = false;
uint32_t batteryLowSinceMs = 0, batteryLowLastMs = 0;

audio_driver::DriverPins codecPins;
AudioBoard               audioBoard(AudioDriverES8388, codecPins);

constexpr uint8_t CODEC_POWER_FIRST_REG = 0x01;
constexpr size_t CODEC_POWER_REG_COUNT = 6;
struct CodecSleepRegisters {
  bool captured;
  uint8_t readMask;
  uint8_t values[CODEC_POWER_REG_COUNT];
};
// Preserve the pre-sleep values through D12 wake, before startup reconfigures the codec.
RTC_DATA_ATTR CodecSleepRegisters codecSleepRegisters{};
RTC_DATA_ATTR bool sleepI2cPinsIsolated = false;
RTC_DATA_ATTR bool sleepPressurePinsIsolated = false;
// ===================== TIMING =====================
unsigned long lastOledMs     =               0;
unsigned long lastBatteryMs  =               0;

// ===================== DISPLAY STATE =====================
bool  updateOLED    =                    false;
float pressure_mmHg =                        0.0f;
float batteryPercent =                      -1.0f;
float batteryVoltage =                       NAN;
float batteryChargeRate =                    NAN;       // percent per hour, positive while charging

// Display and button
enum ScreenMode { SCREEN_STATUS, SCREEN_BATTERY };
ScreenMode screenMode = SCREEN_STATUS;              // short button press switches
uint8_t   displayContent = 0;                       // what is on the display: 0 a message or unknown, 1 status screen, 2 battery screen
bool      oledEnabled = true;
bool      oledReady = false;
uint32_t  oledAttemptMs = 0;
size_t    oledFrameOffset = OLED_FRAME_BYTES;
bool      oledWindowPending = false;
uint32_t  oledFailures = 0;
int       lastOledError = 0;
const char *lastOledOperation = nullptr;
enum class OledSleepResult : uint8_t { NotAttempted, Unavailable, Acknowledged, Failed };
RTC_DATA_ATTR OledSleepResult oledSleepResult = OledSleepResult::NotAttempted;
RTC_DATA_ATTR int oledSleepError = 0;
int       button_raw_state = HIGH;                  // HIGH: released, LOW: pressed
int       button_state = HIGH;                      // debounced
bool      button_ignore_release = false;            // button was still held at boot (wake up), ignore that release
bool      button_long_shown = false;                // the "release to sleep" message is on the display
uint32_t  last_button_change_us = 0;
uint32_t  button_pressed_us = 0;

// ===================== SETTINGS =====================
// Everything the user can change and save with Ps
struct Settings {
  uint8_t  mode;                    // APP_MODE_OFF / PRESSURE / STETHOSCOPE / BOTH, applied at boot
  bool     autostart;               // start measuring at boot
  uint8_t  fs_khz;                  // effective audio sample rate in kHz: 1, 2, 4, 8, 16, 32 or 48
  bool     aud_dec;                 // LH/Lh playback sample-and-hold toggle (key audDec)
  uint8_t  q_bits;                  // quantizer Bq: 1..16 bits, 16 = off
  bool     aa_en;                   // alias filter (AA/Aa): 4th order low-pass at 0.4 fs before the input decimation
  uint8_t  data_out;                // DATA_OUT_USB and/or DATA_OUT_BLE: links that receive the data
  int      out_vol;                 // hardware output volume 0..100
  int      in_vol;                  // hardware input volume 0..100 (9 levels, 3 dB each)
  float    sw_gain;                 // software gain
  bool     hp_en;                   // high-pass on
  bool     lp_en;                   // low-pass on
  float    hp_fc;                   // high-pass cutoff in Hz
  float    lp_fc;                   // low-pass cutoff in Hz
  uint8_t  nc_mode;                 // subtraction: 0 off, 1 result in both ears, 2 left original and right result
  float    nc_gain;                 // gain on the subtracted (left, background) channel
  float    nc_bias;                 // offset in counts added to the result
  uint16_t playback_decim;
  uint16_t usb_decim;
  uint16_t ble_decim;
  uint32_t usb_payload_bps;
  uint32_t ble_payload_bps;
  bool     p_lp_en;                 // pressure low-pass on
  float    p_lp_fc;                 // pressure low-pass cutoff in Hz
  float    p_cal;                   // pressure calibration factor, mmHg = (reading - zero) / p_cal
  uint16_t p_decim;                 // pressure output decimation (every p_decim-th reading is output)
  uint8_t  p_rate;                  // pressure readings per second P_RATE_MIN..P_RATE_MAX (Qr)
  uint8_t  in_src;                  // IN_SRC_LINE1 / LINE2 / TONES / TONES_NOISE
  uint8_t  out_line;                // 1: audio out on Line 1 (LOUT1/ROUT1), 2: Line 2 (LOUT2/ROUT2, headphone)
  float    tone_l_hz;               // simulated left tone frequency
  float    tone_r_hz;               // simulated right tone frequency
  uint16_t tone_l_amp;              // simulated left tone peak amplitude in counts
  uint16_t tone_r_amp;              // simulated right tone peak amplitude in counts
  uint16_t noise_amp;               // simulated white noise peak amplitude in counts (added to both channels)
  uint8_t  log_level;               // LOG_LEVEL_DEBUG .. LOG_LEVEL_NONE
  char     ble_name[STORED_BLE_NAME_MAX + 1]; // Keep space for legacy profiles.
  bool     ble_en;                  // BLE started at boot (advertising and the BLE serial link)
  uint8_t  ble_mode;                // BLE mode: 0 Fast, 1 LowPower, 2 LongRange, 3 Balanced
  int8_t   ble_pwr;                 // BLE transmit power in dBm (advertising, scanning and connection), BLE_PWR_AUTO = default of the mode
  uint32_t serial_baud;             // baud rate of the USB serial port, applied at boot (ignored by native USB)
  uint8_t  oled_contrast;
  bool     fast_i2c;
};

struct StoredProfile {
  uint32_t version;
  Settings values;
};
static_assert(std::is_trivially_copyable<StoredProfile>::value, "Profiles must be byte-copyable");
constexpr uint32_t PROFILE_VERSION = 1;  // Bump when the on-flash layout changes.
constexpr char ACTIVE_PROFILE_KEY[] = "activeProfile";
constexpr const char *PROFILE_KEYS[] = {"profile0", "profile1"};
enum class ProfileRead : uint8_t { Missing, Loaded, Invalid };

Settings settings;
// Version of `settings` for the audio task. The audio task has a higher priority than the main loop and can interrupt it
// in the middle of commitSettings(), so it must not copy a half written struct. commitSettings() makes the version odd
// while it writes (settings and the filter coefficients) and even again when done; the audio task copies only when the
// version is even and unchanged after the copy, otherwise it keeps the previous copy for this block (it never waits).
volatile uint32_t settings_version = 0;
volatile bool data_reporting = false;   // continuous data output (not saved)

enum class CommandSource : uint8_t { Usb, Ble };   // command received over USB serial or BLE serial
BLESerial       ble;                // BLE serial interface
bool            ble_on = false;     // BLE was started (settings.ble_en and begin() succeeded)
LineReader<128> serial_lr;          // collects USB serial characters to a command line
LineReader<128> ble_lr;             // collects BLE serial characters to a command line
char            serial_input_buff[128];
char            ble_input_buff[128];

// ES8388 writes over I2C. The bus sometimes reports an error (Wire endTransmission 4), so a write is tried up to 3 times.
// The values last written are remembered, a write is only done when the value changes.
int      codec_out_vol    = -1;                  // output volume as last written to the codec (-1: unknown)
int      codec_in_vol     = -1;                  // input volume as last written to the codec
uint32_t codec_i2c_errors = 0;                   // failed tries since boot, shown by the i command
enum { CODEC_MUTE, CODEC_VOLUME, CODEC_IN_VOLUME };
int lastCodecOperation = -1, lastCodecStatus = 0;
int lastCodecRegister = -1;
const char *lastSettingsFailure = nullptr;
bool lastSettingsRollbackIncomplete = false;
struct ProfileDeviceResult {
  const char *failure = nullptr;
  bool recovered = false;
};
ProfileDeviceResult profileClock, profilePressure, profileAudio, profileOled, profileRadio;
char activeBleName[BLE_NAME_MAX + 1]{};
int8_t activeBlePower = BLE_PWR_AUTO;
struct I2cRecoveryReport {
  uint32_t attempts = 0;
  uint32_t controllerFailures = 0;
  bool automatic = false;
  bool reopened = false;
  bool linesSampled = false;
  bool sdaHigh = false;
  bool sclHigh = false;
  const char *pressure = "unchecked";
  const char *codec = "unchecked";
  const char *gauge = "unchecked";
  const char *oled = "unchecked";
};
I2cRecoveryReport i2cRecovery;
bool sharedI2cOnline = false;
bool sharedI2cCheckPending = false;
uint32_t foregroundPasses = 0, pressureAccepted = 0;
uint32_t pressureSampleUs = 0, pressureServiceMaxUs = 0, oledServiceMaxUs = 0;
bool pressureSampleValid = false;
uint16_t lastMprError = 0;
uint8_t lastMprI2cStatus = 0;

// ===================== HELPERS =====================

// Keep the background logger on USB. The foreground command dispatcher owns
// this bounded staging buffer for the duration of one command.
void replyLine(Print &output, int level, const char *format, ...) {
  if (level != REPLY_QUERY && logGetLevel() > level) return;
  const char *label = level == REPLY_QUERY ? "#" :
      level == LOG_LEVEL_INFO ? "INFO" : level == LOG_LEVEL_WARN ? "WARN" : "ERROR";
  va_list args;
  va_start(args, format);
  logVPrintLevellnTo(output, label, format, args);
  va_end(args);
}

bool enqueueOutput(OutputQueue &queue, const char *data, size_t length, size_t reserve) {
  portENTER_CRITICAL(&outputProducerLock);
  const bool queued = queue.capacity() - queue.available() >= length + reserve &&
                      queue.push(data, length) == length;
  portEXIT_CRITICAL(&outputProducerLock);
  return queued;
}

class CommandReply : public Stream {
public:
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
  size_t write(uint8_t value) override { return write(&value, 1); }

  size_t write(const uint8_t *data, size_t length) override {
    if (!prefixLines) return append(data, length);
    for (size_t i = 0; i < length; ++i) {
      if (lineStart && !append(reinterpret_cast<const uint8_t *>("[#] "), 4)) return i;
      if (!append(data + i, 1)) return i;
      lineStart = data[i] == '\n';
    }
    return length;
  }

  void clear() {
    used = 0;
    overflow = false;
    lineStart = true;
  }

  void printBleStats(BLESerial &radio) {
    prefixLines = true;
    radio.printStats(*this);
    prefixLines = false;
  }

  void enqueue(OutputQueue &queue) {
    if (overflow) {
      ++replyDrops;
      clear();
      replyLine(*this, LOG_LEVEL_ERROR, "Command reply too long.");
    }
    if (used && !enqueueOutput(queue, buffer, used, 0)) ++replyDrops;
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

  char buffer[REPLY_BYTES];
  size_t used = 0;
  bool overflow = false;
  bool prefixLines = false;
  bool lineStart = true;
};

class DiagnosticQueue : public Print {
public:
  size_t write(uint8_t value) override { return write(&value, 1); }
  size_t write(const uint8_t *data, size_t length) override {
    portENTER_CRITICAL(&lock);
    for (size_t i = 0; i < length; ++i) {
      if (data[i] == '\n') {
        if (!discard && used) {
          pending.text[used++] = '\n';
          pending.length = used;
          if (!lines.push(pending)) ++drops;
        } else if (discard) {
          ++drops;
        }
        used = 0;
        discard = false;
      } else if (data[i] != '\r') {
        if (used < sizeof(pending.text) - 1) pending.text[used++] = data[i];
        else discard = true;
      }
    }
    portEXIT_CRITICAL(&lock);
    return length;
  }

  void drain() {
    Line line;
    while (lines.peek(line) && enqueueOutput(usb_out_buff, line.text, line.length, REPLY_BYTES)) lines.consume();
  }

  uint32_t dropped() {
    portENTER_CRITICAL(&lock);
    const uint32_t count = drops;
    portEXIT_CRITICAL(&lock);
    return count;
  }

private:
  struct Line { char text[256]; uint16_t length; };
  RingBuffer<Line, 16> lines;
  portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
  Line pending{};
  size_t used = 0;
  uint32_t drops = 0;
  bool discard = false;
};

CommandReply commandReply;
DiagnosticQueue firmwareDiagnostics, bleDiagnostics;

enum class ReplyAction : uint8_t { None, StopBle, RestartBle, ApplyProfileRadio, Reboot, Sleep };
std::atomic<ReplyAction> replyAction{ReplyAction::None};
CommandSource actionSource = CommandSource::Usb;
uint32_t actionStartedMs = 0;
uint32_t actionReplyBusyMs = 0;
bool actionClosingPeer = false;
bool bleShutdownIncomplete = false;
bool sleepRestoreBle = false;
bool sleepForLowBattery = false;
bool sleepRetryDeferred = false;
uint32_t sleepRejectedMs = 0;

void scheduleReplyAction(ReplyAction action, CommandSource source);
void handleLinkCommand(const char *cmd, CommandReply &output, CommandSource source);
void handleParameterCommand(const char *cmd, CommandReply &output, CommandSource source);

void scheduleReplyAction(ReplyAction action, CommandSource source) {
  actionSource = source;
  actionStartedMs = actionReplyBusyMs = millis();
  actionClosingPeer = false;
  replyAction = action;
}

void publishPressureTelemetry(float mmHg, bool valid, uint32_t sampleUs) {
  portENTER_CRITICAL(&pressureTelemetryLock);
  pressureTelemetry = {mmHg, pressureTelemetry.sequence + 1, sampleUs, valid};
  portEXIT_CRITICAL(&pressureTelemetryLock);
}

PressureTelemetry snapshotPressureTelemetry() {
  portENTER_CRITICAL(&pressureTelemetryLock);
  const auto sample = pressureTelemetry;
  portEXIT_CRITICAL(&pressureTelemetryLock);
  return sample;
}

float clampf(float value, float minValue, float maxValue) {
  if (value < minValue) return minValue;
  if (value > maxValue) return maxValue;
  return value;
}

const char *inputName(int src) {
  return (src == IN_SRC_LINE1) ? "L1" : (src == IN_SRC_LINE2) ? "L2" : (src == IN_SRC_TONES) ? "SIM" : "SIM+N";
}

const char *modeName(int mode) {
  return (mode == APP_MODE_PRESSURE)    ? "Pressure"    :
         (mode == APP_MODE_STETHOSCOPE) ? "Stethoscope" :
         (mode == APP_MODE_BOTH)        ? "Both"        :
         (mode == APP_MODE_OFF)         ? "Off"         : "Unavailable";
}

// Parse up to n numbers separated by commas/spaces, returns the number parsed, -1 on garbage
int parseNumbers(const char *p, double *out, int n) {
  int count = 0;
  while (*p == ' ' || *p == '\t') p++;
  while (*p) {
    if (count == n) return -1;
    char *end;
    errno = 0;
    double v = strtod(p, &end);
    if (end == p || errno == ERANGE || !isfinite(v)) return -1;
    out[count++] = v;
    p = end;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == ',') {
      ++p;
      while (*p == ' ' || *p == '\t') p++;
      if (!*p) return -1;
    } else if (*p && p == end) {
      return -1;
    }
  }
  return count;
}

// ===================== SETTINGS HANDLING =====================

void setDefaults(Settings &s) {
  s.mode        = APP_MODE_BOTH;
  s.autostart   = true;
  s.fs_khz      = FS_KHZ_DEFAULT;
  s.aa_en       = true;
  s.q_bits      = 16;
  s.aud_dec     = false;                 // playback remains full-rate until LH
  s.data_out    = DATA_OUT_USB;
  s.out_vol     = AUDIO_OUTPUT_VOLUME;
  s.in_vol      = AUDIO_INPUT_VOLUME;
  s.sw_gain     = SW_GAIN_DEFAULT;
  s.hp_en       = false;
  s.lp_en       = false;
  s.hp_fc       = HP_CUTOFF_DEFAULT_HZ;
  s.lp_fc       = LP_CUTOFF_DEFAULT_HZ;
  s.nc_mode     = 0;
  s.nc_gain     = NOISE_LEFT_SCALE_DEFAULT;
  s.nc_bias     = 0.0f;
  s.playback_decim = s.usb_decim = s.ble_decim = AUDIO_DECIMATION_DEFAULT;
  s.usb_payload_bps = DEFAULT_USB_PAYLOAD_BPS;
  s.ble_payload_bps = DEFAULT_BLE_PAYLOAD_BPS;
  s.p_lp_en     = false;
  s.p_lp_fc     = P_LP_FC_DEFAULT;
  s.p_cal       = P_CAL_DEFAULT;
  s.p_decim     = 1;
  s.p_rate      = P_RATE_DEFAULT;
  s.in_src      = IN_SRC_LINE1;
  s.out_line    = 2;
  s.tone_l_hz   = SIM_TONE_L_HZ_DEFAULT;
  s.tone_r_hz   = SIM_TONE_R_HZ_DEFAULT;
  s.tone_l_amp  = SIM_TONE_AMP_DEFAULT;
  s.tone_r_amp  = SIM_TONE_AMP_DEFAULT;
  s.noise_amp   = SIM_NOISE_AMP_DEFAULT;
  s.log_level   = LOG_LEVEL_INFO;
  strlcpy(s.ble_name, BLE_NAME, sizeof(s.ble_name));
  s.ble_en      = false;                   // BLE off: its radio bursts are audible in the microphone signal, start it with LB
  s.ble_mode    = BLE_MODE_DEFAULT;
  s.ble_pwr     = BLE_PWR_AUTO;
  s.serial_baud = BAUDRATE;
  s.oled_contrast = OLED_DEFAULT_CONTRAST;
  s.fast_i2c = false;
}

// Returns nullptr if the settings are usable, otherwise the reason they are not
const char *settingsError(const Settings &s) {
  if (!isfinite(s.sw_gain) || !isfinite(s.hp_fc) || !isfinite(s.lp_fc) ||
      !isfinite(s.nc_gain) || !isfinite(s.nc_bias) || !isfinite(s.p_lp_fc) ||
      !isfinite(s.p_cal) || !isfinite(s.tone_l_hz) || !isfinite(s.tone_r_hz))
    return "settings must be finite";
  if (s.mode > APP_MODE_BOTH)                                  return "mode must be 0, 1, 2 or 3";
  if (s.out_vol < 0 || s.out_vol > 100)                        return "output gain must be 0..100";
  if (s.in_vol  < 0 || s.in_vol  > 100)                        return "input gain must be 0..100";
  if (s.q_bits < 1 || s.q_bits > 16)                           return "quantizer bits must be 1..16";
  if (s.sw_gain < SW_GAIN_MIN || s.sw_gain > SW_GAIN_MAX)      return "software gain is out of range";
  if (!FS_KHZ_VALID(s.fs_khz)) return "sample rate must be 1, 2, 4, 8, 16, 32 or 48 kHz";
  const float fs = s.fs_khz * 1000.0f;
  if (s.hp_fc < HP_CUTOFF_MIN_HZ || s.hp_fc > HP_CUTOFF_MAX_HZ(fs)) return "high-pass cutoff is out of range for this sample rate";
  if (s.lp_fc < LP_CUTOFF_MIN_HZ(fs) || s.lp_fc > LP_CUTOFF_MAX_HZ(fs)) return "low-pass cutoff is out of range for this sample rate";
  if (s.hp_en && s.lp_en && s.hp_fc >= s.lp_fc)                return "high-pass cutoff must be below low-pass cutoff";
  if (s.nc_mode > 2)                                           return "subtraction mode must be 0, 1 or 2";
  if (s.nc_gain < NOISE_LEFT_SCALE_MIN || s.nc_gain > NOISE_LEFT_SCALE_MAX) return "subtraction gain is out of range";
  if (s.nc_bias < -NC_BIAS_MAX || s.nc_bias > NC_BIAS_MAX)     return "subtraction bias is out of range";
  if (s.playback_decim < 1 || s.playback_decim > AUDIO_DECIMATION_MAX ||
      s.usb_decim < 1 || s.usb_decim > AUDIO_DECIMATION_MAX ||
      s.ble_decim < 1 || s.ble_decim > AUDIO_DECIMATION_MAX) return "decimation is out of range";
  if (s.p_rate < P_RATE_MIN || s.p_rate > P_RATE_MAX)          return "pressure reading rate must be 1 to 100 per second";
  if (s.p_lp_fc < P_LP_FC_MIN || s.p_lp_fc > P_LP_FC_MAX(s.p_rate)) return "pressure low-pass cutoff is out of range for this reading rate (0.1 Hz to 0.4 x rate)";
  if (s.p_cal < P_CAL_MIN || s.p_cal > P_CAL_MAX)              return "pressure calibration factor is out of range";
  if (s.p_decim < 1 || s.p_decim > P_DECIM_MAX)                return "pressure decimation is out of range";
  if (s.ble_mode > 3)                                          return "BLE mode must be 0..3";
  if (s.ble_pwr != BLE_PWR_AUTO && (s.ble_pwr < BLE_PWR_MIN || s.ble_pwr > BLE_PWR_MAX)) return "BLE power is out of range";
  if (s.in_src < IN_SRC_LINE1 || s.in_src > IN_SRC_TONES_NOISE) return "input source must be 1..4";
  if (s.out_line < 1 || s.out_line > 2)                        return "output line must be 1 or 2";
  if (s.tone_l_hz < SIM_TONE_HZ_MIN || s.tone_l_hz > SIM_TONE_HZ_MAX) return "left tone frequency is out of range (1 Hz to 100 kHz)";
  if (s.tone_r_hz < SIM_TONE_HZ_MIN || s.tone_r_hz > SIM_TONE_HZ_MAX) return "right tone frequency is out of range (1 Hz to 100 kHz)";
  if (s.tone_l_amp > SIM_AMP_MAX || s.tone_r_amp > SIM_AMP_MAX || s.noise_amp > SIM_AMP_MAX) return "amplitude must be 0..32767";
  return nullptr;
}

// Moves stored values into their valid ranges (NVS content can be old or damaged)
void sanitizeSettings(Settings &s) {
  Settings d; setDefaults(d);
  if (s.mode > APP_MODE_BOTH) s.mode = d.mode;
  s.out_vol     = (int)clampf((float)s.out_vol, 0.0f, 100.0f);
  s.in_vol      = (int)clampf((float)s.in_vol,  0.0f, 100.0f);
  s.sw_gain     = clampf(s.sw_gain,  SW_GAIN_MIN, SW_GAIN_MAX);
  if (s.q_bits < 1 || s.q_bits > 16) s.q_bits = d.q_bits;
  if (!FS_KHZ_VALID(s.fs_khz)) s.fs_khz = d.fs_khz;
  const float fs = s.fs_khz * 1000.0f;
  s.hp_fc       = clampf(s.hp_fc,    HP_CUTOFF_MIN_HZ, HP_CUTOFF_MAX_HZ(fs));
  s.lp_fc       = clampf(s.lp_fc,    LP_CUTOFF_MIN_HZ(fs), LP_CUTOFF_MAX_HZ(fs));
  s.nc_gain     = clampf(s.nc_gain,  NOISE_LEFT_SCALE_MIN, NOISE_LEFT_SCALE_MAX);
  s.nc_bias     = clampf(s.nc_bias,  -NC_BIAS_MAX, NC_BIAS_MAX);
  if (s.nc_mode > 2) s.nc_mode = d.nc_mode;
  if (s.playback_decim < 1 || s.playback_decim > AUDIO_DECIMATION_MAX) s.playback_decim = d.playback_decim;
  if (s.usb_decim < 1 || s.usb_decim > AUDIO_DECIMATION_MAX) s.usb_decim = d.usb_decim;
  if (s.ble_decim < 1 || s.ble_decim > AUDIO_DECIMATION_MAX) s.ble_decim = d.ble_decim;
  if (s.usb_payload_bps < MIN_PAYLOAD_BPS || s.usb_payload_bps > MAX_PAYLOAD_BPS) s.usb_payload_bps = d.usb_payload_bps;
  if (s.ble_payload_bps < MIN_PAYLOAD_BPS || s.ble_payload_bps > MAX_PAYLOAD_BPS) s.ble_payload_bps = d.ble_payload_bps;
  s.data_out   &= DATA_OUT_ALL;
  if (s.p_rate < P_RATE_MIN || s.p_rate > P_RATE_MAX) s.p_rate = d.p_rate;
  s.p_lp_fc     = clampf(s.p_lp_fc, P_LP_FC_MIN, P_LP_FC_MAX(s.p_rate));
  s.p_cal       = clampf(s.p_cal, P_CAL_MIN, P_CAL_MAX);
  if (s.p_decim < 1 || s.p_decim > P_DECIM_MAX) s.p_decim = d.p_decim;
  if (s.ble_mode > 3) s.ble_mode = d.ble_mode;
  if (s.ble_pwr != BLE_PWR_AUTO && (s.ble_pwr < BLE_PWR_MIN || s.ble_pwr > BLE_PWR_MAX)) s.ble_pwr = d.ble_pwr;
  if (s.in_src < IN_SRC_LINE1 || s.in_src > IN_SRC_TONES_NOISE) s.in_src = d.in_src;
  if (s.out_line < 1 || s.out_line > 2) s.out_line = d.out_line;
  s.tone_l_hz   = clampf(s.tone_l_hz, SIM_TONE_HZ_MIN, SIM_TONE_HZ_MAX);
  s.tone_r_hz   = clampf(s.tone_r_hz, SIM_TONE_HZ_MIN, SIM_TONE_HZ_MAX);
  if (s.tone_l_amp > SIM_AMP_MAX) s.tone_l_amp = d.tone_l_amp;
  if (s.tone_r_amp > SIM_AMP_MAX) s.tone_r_amp = d.tone_r_amp;
  if (s.noise_amp  > SIM_AMP_MAX) s.noise_amp  = d.noise_amp;
  if (s.log_level > LOG_LEVEL_NONE) s.log_level = d.log_level;
  if (s.serial_baud < 9600 || s.serial_baud > 2000000) s.serial_baud = d.serial_baud;
  if (s.hp_en && s.lp_en && s.hp_fc >= s.lp_fc) { s.hp_fc = d.hp_fc; s.lp_fc = d.lp_fc; }
}

bool setBleName(Settings &profile, const char *name, Print &output) {
  if (!*name) return false;
  for (const char *c = name; *c; ++c) if (*c < 32 || *c > 126) return false;
  strlcpy(profile.ble_name, name, BLE_NAME_MAX + 1);
  if (strlen(name) > BLE_NAME_MAX) replyLine(output, LOG_LEVEL_WARN, "BLE name shortened to '%s'", profile.ble_name);
  return true;
}

bool saveSettings(const Settings &s) {
  if (settingsError(s)) return false;
  Preferences prefs;
  if (!prefs.begin(PREF_NAMESPACE, false)) return false;

  // Verify the inactive slot before publishing its index. A reset before the
  // index is committed leaves the previous slot (or legacy keys) selected.
  const uint8_t active = prefs.getUChar(ACTIVE_PROFILE_KEY, 0xff);
  const uint8_t slot = active == 0 ? 1 : 0;
  const StoredProfile candidate{PROFILE_VERSION, s};
  StoredProfile verified{};
  return prefs.putBytes(PROFILE_KEYS[slot], &candidate, sizeof(candidate)) == sizeof(candidate) &&
         prefs.getBytes(PROFILE_KEYS[slot], &verified, sizeof(verified)) == sizeof(verified) &&
         memcmp(&candidate, &verified, sizeof(candidate)) == 0 &&
         prefs.putUChar(ACTIVE_PROFILE_KEY, slot) == sizeof(slot);
}

ProfileRead readSettings(Settings &s, Print &output) {
  Preferences prefs;
  if (!prefs.begin(PREF_NAMESPACE, true)) return ProfileRead::Missing;

  Settings loaded{};
  setDefaults(loaded);
  if (prefs.isKey(ACTIVE_PROFILE_KEY)) {
    const uint8_t slot = prefs.getUChar(ACTIVE_PROFILE_KEY, 0xff);
    StoredProfile saved{};
    if (slot >= 2 || prefs.getBytesLength(PROFILE_KEYS[slot]) != sizeof(saved) ||
        prefs.getBytes(PROFILE_KEYS[slot], &saved, sizeof(saved)) != sizeof(saved) ||
        saved.version != PROFILE_VERSION || settingsError(saved.values) ||
        saved.values.serial_baud < 9600 || saved.values.serial_baud > 2000000 ||
        saved.values.log_level > LOG_LEVEL_NONE || (saved.values.data_out & ~DATA_OUT_ALL) ||
        saved.values.usb_payload_bps < MIN_PAYLOAD_BPS || saved.values.usb_payload_bps > MAX_PAYLOAD_BPS ||
        saved.values.ble_payload_bps < MIN_PAYLOAD_BPS || saved.values.ble_payload_bps > MAX_PAYLOAD_BPS ||
        strnlen(saved.values.ble_name, sizeof(saved.values.ble_name)) > BLE_NAME_MAX) return ProfileRead::Invalid;
    loaded = saved.values;
    if (!setBleName(loaded, saved.values.ble_name, output)) return ProfileRead::Invalid;
    s = loaded;
    return ProfileRead::Loaded;
  }

  if (!prefs.isKey("outVol")) return ProfileRead::Missing;
  loaded.mode        = prefs.getUChar ("mode",      loaded.mode);
  loaded.autostart   = prefs.getBool  ("autoStart", loaded.autostart);
  loaded.fs_khz      = prefs.getUChar ("fsKhz",     loaded.fs_khz);
  loaded.aa_en       = prefs.getBool  ("aaFilt",    loaded.aa_en);
  loaded.q_bits      = prefs.getUChar ("qBits",     loaded.q_bits);
  loaded.aud_dec     = prefs.getBool  ("audDec",    loaded.aud_dec);
  loaded.data_out    = prefs.getUChar ("dataOut",   loaded.data_out);
  loaded.in_src      = prefs.getUChar ("inSrc",     loaded.in_src);
  loaded.out_line    = prefs.getUChar ("outLine",   loaded.out_line);
  loaded.tone_l_hz   = prefs.getFloat ("tlHz",      loaded.tone_l_hz);
  loaded.tone_r_hz   = prefs.getFloat ("trHz",      loaded.tone_r_hz);
  loaded.tone_l_amp  = prefs.getUShort("tlAmp",     loaded.tone_l_amp);
  loaded.tone_r_amp  = prefs.getUShort("trAmp",     loaded.tone_r_amp);
  loaded.noise_amp   = prefs.getUShort("nsAmp",     loaded.noise_amp);
  loaded.out_vol     = prefs.getInt   ("outVol",    loaded.out_vol);
  loaded.in_vol      = prefs.getInt   ("inVol",     loaded.in_vol);
  loaded.sw_gain     = prefs.getFloat ("swGain",    loaded.sw_gain);
  loaded.hp_en       = prefs.getBool  ("hpEn",      loaded.hp_en);
  loaded.lp_en       = prefs.getBool  ("lpEn",      loaded.lp_en);
  loaded.hp_fc       = prefs.getFloat ("hpFc",      loaded.hp_fc);
  loaded.lp_fc       = prefs.getFloat ("lpFc",      loaded.lp_fc);
  loaded.nc_mode     = prefs.getUChar ("ncMode",    loaded.nc_mode);
  loaded.nc_gain     = prefs.getFloat ("ncScale",   loaded.nc_gain);
  loaded.nc_bias     = prefs.getFloat ("ncBias",    loaded.nc_bias);
  const int legacyDecimation = prefs.getInt("plotDecim", AUDIO_DECIMATION_DEFAULT);
  const uint16_t migrated = legacyDecimation >= 1 && legacyDecimation <= AUDIO_DECIMATION_MAX ?
      static_cast<uint16_t>(legacyDecimation) : AUDIO_DECIMATION_DEFAULT;
  loaded.playback_decim = prefs.getUShort("playDecim", migrated);
  loaded.usb_decim = prefs.getUShort("usbDecim", migrated);
  loaded.ble_decim = prefs.getUShort("bleDecim", migrated);
  loaded.usb_payload_bps = prefs.getUInt("usbPayload", DEFAULT_USB_PAYLOAD_BPS);
  loaded.ble_payload_bps = prefs.getUInt("blePayload", DEFAULT_BLE_PAYLOAD_BPS);
  loaded.log_level   = prefs.getUChar ("logLvl",    loaded.log_level);
  loaded.serial_baud = prefs.getUInt  ("baud",      loaded.serial_baud);
  loaded.ble_en      = prefs.getBool  ("bleEn",     loaded.ble_en);
  loaded.p_lp_en     = prefs.getBool  ("pLpEn",     loaded.p_lp_en);
  loaded.p_lp_fc     = prefs.getFloat ("pLpFc",     loaded.p_lp_fc);
  loaded.p_cal       = prefs.getFloat ("pCal",      loaded.p_cal);
  loaded.p_decim     = prefs.getUShort("pDecim",    loaded.p_decim);
  loaded.p_rate      = prefs.getUChar ("pRate",     loaded.p_rate);
  loaded.ble_mode    = prefs.getUChar ("bleMode",   loaded.ble_mode);
  loaded.ble_pwr     = prefs.getChar  ("blePwr",    loaded.ble_pwr);
  loaded.oled_contrast = prefs.getUChar("oledContrast", OLED_DEFAULT_CONTRAST);
  loaded.fast_i2c = prefs.getBool("fastI2c", false);
  String name   = prefs.getString("bleName",   loaded.ble_name);
  setBleName(loaded, name.c_str(), output);
  sanitizeSettings(loaded);
  if (settingsError(loaded)) return ProfileRead::Invalid;
  s = loaded;
  return ProfileRead::Loaded;
}

bool clearSettings() {
  Preferences prefs;
  if (!prefs.begin(PREF_NAMESPACE, false)) return false;
  return prefs.clear();
}

void publishSettings(const Settings &next) {
  settings_version = settings_version + 1; // odd: the audio task keeps its previous copy
  __sync_synchronize();
  settings = next;
  updateFilterCoefficients();
  __sync_synchronize();
  settings_version = settings_version + 1;
}

bool commitSettings(Print &output, const Settings &next);
bool commitModeSettings(Print &output, const Settings &next, bool run);

// ===================== AUDIO FILTERING =====================

// The audio filters. They are used by the audio task (sections 2 and 3 of the processing chain) on every sample of
// the left and the right channel. Each stage can be switched on and off (FH/Fh, FL/Fl) and the cutoff
// frequencies are set with the Fh and Fl commands.
//
// What a filter does: a high-pass filter lets high frequencies through and blocks low frequencies, a low-pass
// filter does the opposite. The cutoff frequency fc is where the signal is reduced to 71 % (-3 dB).
// Both filters here are "IIR" filters: the new output sample is calculated from the new input sample and from
// the previous samples, so the filter needs a small memory per channel (ChannelFilterState). fs is the
// sample rate (set with R, 16000 samples per second by default).
//
//   Stage 1 High-pass   y[n] = a * ( y[n-1] + x[n] - x[n-1] )          a = exp(-2 * pi * fc / fs)
//           x = input, y = output, [n] = this sample, [n-1] = the previous sample.
//           A constant (DC) input gives x[n] - x[n-1] = 0, so the output decays to 0. This removes the DC offset
//           of the microphone amplifier and slow rumble (handling noise). Reduces by 6 dB per octave below fc.
//
//   Stage 2 Gain        y = x * software gain                          (Gs command)
//
//   Stage 3 Low-pass    s1 += b * ( x  - s1 )                          b = 1 - exp(-2 * pi * fc / fs)
//                       s2 += b * ( s1 - s2 )                          output = s2
//           Each line moves a stored value s a fraction b of the way towards its input, which smooths the signal
//           (a running average with a decaying memory). Two of these stages in a row make a steeper low-pass:
//           each stage is -3 dB at fc, together -6 dB at fc and 12 dB per octave above. Removes hiss and
//           high frequency noise above what is needed (heart sounds are mostly below 400 Hz).
//
// The coefficients a and b only depend on fc and fs, so they are calculated once when the cutoff changes
// (updateFilterCoefficients) and not for every sample. The exponential function is slow, the loops in the audio
// task (sections 2 and 3) only use multiplications and additions.

void updateFilterCoefficients() {
  const float fs = settings.fs_khz * 1000.0f;
  hpAlpha = expf(-2.0f * PI * settings.hp_fc / fs);
  lpAlpha = 1.0f - expf(-2.0f * PI * settings.lp_fc / fs);

  // Alias filter (AA): 4th order Butterworth low-pass at 0.4 fs, calculated for the codec rate hw (it runs before the
  // input decimation). Two biquads with the Q of a 4th order Butterworth, Q = 1 / (2 cos(pi/8)) and 1 / (2 cos(3 pi/8)),
  // standard low-pass biquad (bilinear design): w0 = 2 pi fc / hw, alpha = sin(w0) / (2 Q),
  //   b0 = b2 = (1 - cos w0) / 2 / a0,  b1 = (1 - cos w0) / a0,  a1 = -2 cos w0 / a0,  a2 = (1 - alpha) / a0,  a0 = 1 + alpha.
  const float hw = HW_KHZ(settings.fs_khz) * 1000.0f;
  const float w0 = 2.0f * PI * 0.4f * fs / hw, cw = cosf(w0);
  const float q[2] = {0.5411961f, 1.3065630f};
  AaCoef c;
  for (int k = 0; k < 2; k++) {
    const float alpha = sinf(w0) / (2.0f * q[k]), inv = 1.0f / (1.0f + alpha);
    c.b0[k] = 0.5f * (1.0f - cw) * inv;
    c.b1[k] = (1.0f - cw) * inv;
    c.a1[k] = -2.0f * cw * inv;
    c.a2[k] = (1.0f - alpha) * inv;
  }
  aaCoef = c;
}

// Rounds to the nearest whole number, halves to the even number, exactly like lrintf() but without the library call.
// Adding 1.5 * 2^23 (12582912) moves the number into the range 2^23 .. 2^24 where a float can only hold whole numbers:
// the addition itself does the rounding, and the whole number is then the lowest part of the bit pattern of the sum
// (the pattern of 12582912.0f is 0x4B400000, every +1 adds 1 to the pattern). Valid for values between -4194304 and
// +4194303; the value is limited to +-4000000 first. Filtered audio is at most a few hundred thousand counts (16 bit
// input, gain up to 16), and everything beyond 16 bit is clipped later anyway. Used in the audio task (several places).
static inline int32_t roundToInt(float x) {
  x = (x > 4000000.0f) ? 4000000.0f : (x < -4000000.0f) ? -4000000.0f : x;
  const float t = x + 12582912.0f;
  int32_t bits;
  memcpy(&bits, &t, sizeof(bits));
  return bits - 0x4B400000;
}

void resetAudioFilterState() {
  leftFilterState = {0.0f, 0.0f, 0.0f, 0.0f};
  rightFilterState = {0.0f, 0.0f, 0.0f, 0.0f};
  memset(aaState, 0, sizeof(aaState));
}

// ===================== DATA OUTPUT AND BLUETOOTH =====================

enum TelemetryLayout : uint8_t {
  NO_TELEMETRY, PRESSURE_ROWS, STEREO_ROWS, RESULT_ROWS, SUBTRACTED_ROWS,
  STEREO_PRESSURE_ROWS, RESULT_PRESSURE_ROWS, SUBTRACTED_PRESSURE_ROWS
};

struct TelemetryStream {
  uint32_t generation = 0;
  bool active = false;
};

struct TelemetrySnapshot {
  uint32_t generation[2];
  uint8_t links;
  int mode;
};

TelemetryStream telemetryStreams[2];
TelemetryLayout activeTelemetryLayout = NO_TELEMETRY;
int telemetryMode = APP_MODE_OFF;
bool usbTelemetryConnected = false;
bool usbHostPolling = false;
bool usbLinkPresent = false;
bool usbDisconnectPending = false;
uint32_t usbDisconnectAtMs = 0;
uint32_t usbQueueResets = 0;

TelemetryLayout telemetryLayout(int mode, uint8_t subtraction);
TelemetrySnapshot snapshotTelemetry();

TelemetryLayout telemetryLayout(int mode, uint8_t subtraction) {
  if (mode == APP_MODE_PRESSURE) return PRESSURE_ROWS;
  if (mode == APP_MODE_STETHOSCOPE) return static_cast<TelemetryLayout>(STEREO_ROWS + subtraction);
  if (mode == APP_MODE_BOTH) return static_cast<TelemetryLayout>(STEREO_PRESSURE_ROWS + subtraction);
  return NO_TELEMETRY;
}

void printTelemetryHeaders(Print &output) {
  static constexpr const char *fields[] = {
    "",
    "pressure_mmHg",
    "left_counts,right_counts",
    "result_counts",
    "left_counts,result_counts",
    "left_counts,right_counts,pressure_mmHg(optional)",
    "result_counts,pressure_mmHg(optional)",
    "left_counts,result_counts,pressure_mmHg(optional)"
  };
  const auto layout = telemetryLayout(appMode, settings.nc_mode);
  if (layout == NO_TELEMETRY) replyLine(output, REPLY_QUERY, "No telemetry fields in the current configuration.");
  else replyLine(output, REPLY_QUERY, "STETHOSCOPE_FIELDS,%s", fields[layout]);
}

void refreshTelemetryStreams() {
  const auto layout = telemetryLayout(appMode, settings.nc_mode);
  usbHostPolling = Serial;
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  // HWCDC can stop reporting an open monitor when its IN endpoint is backpressured.
  // Keep any queued suffix while USB bus traffic still shows an attached host.
  usbLinkPresent = usbHostPolling || Serial.isPlugged();
#else
  usbLinkPresent = usbHostPolling;
#endif
  const uint32_t now = millis();
  if (usbLinkPresent) usbDisconnectPending = false;
  else if (!usbDisconnectPending && usbTelemetryConnected) {
    usbDisconnectPending = true;
    usbDisconnectAtMs = now;
  }
  // Debounce loss of the bus because native USB presence can briefly fluctuate.
  const bool usbExpired = usbDisconnectPending && now - usbDisconnectAtMs >= USB_DISCONNECT_MS;
  portENTER_CRITICAL(&outputProducerLock);
  if (usbExpired && usbTelemetryConnected) {
    usb_out_buff.clear();
    ++usbQueueResets;
  }
  usbTelemetryConnected = usbHostPolling || (usbTelemetryConnected && !usbExpired);
  const uint8_t readyLinks = (usbTelemetryConnected ? DATA_OUT_USB : 0) | (ble_subscribed ? DATA_OUT_BLE : 0);
  const uint8_t links = measurement_running && data_reporting && layout != NO_TELEMETRY
                           ? settings.data_out & readyLinks : 0;
  for (size_t index = 0; index < 2; ++index) {
    auto &stream = telemetryStreams[index];
    const bool active = links & TELEMETRY_LINKS[index];
    if (active != stream.active || layout != activeTelemetryLayout) {
      ++stream.generation;
      stream.active = active;
    }
  }
  activeTelemetryLayout = layout;
  telemetryMode = appMode;
  portEXIT_CRITICAL(&outputProducerLock);
}

TelemetrySnapshot snapshotTelemetry() {
  portENTER_CRITICAL(&outputProducerLock);
  const TelemetrySnapshot state{
    {telemetryStreams[0].generation, telemetryStreams[1].generation},
    static_cast<uint8_t>((telemetryStreams[0].active ? DATA_OUT_USB : 0) |
                         (telemetryStreams[1].active && ble_subscribed ? DATA_OUT_BLE : 0)),
    telemetryMode
  };
  portEXIT_CRITICAL(&outputProducerLock);
  return state;
}

// Each producer passes complete LF-terminated records. The audio task queues
// one batch per link and the foreground queues individual pressure-only rows.
void queueTelemetryBlock(size_t index, const char *text, size_t len, uint32_t generation, TelemetryLayout layout);
void queueTelemetryBlock(size_t index, const char *text, size_t len, uint32_t generation, TelemetryLayout layout) {
  if (len == 0) return;
  const bool usb = index == 0;
  auto &buffer = usb ? usb_out_buff : ble_out_buff;
  portENTER_CRITICAL(&outputProducerLock);
  auto &stream = telemetryStreams[index];
  if (!stream.active || stream.generation != generation || layout != activeTelemetryLayout ||
      (!usb && !ble_subscribed) || replyAction != ReplyAction::None) {
    portEXIT_CRITICAL(&outputProducerLock);
    return;
  }
  const size_t free = buffer.capacity() - buffer.available();
  const size_t room = free > REPLY_BYTES ? free - REPLY_BYTES : 0;
  size_t keep = min(len, room);
  while (keep > 0 && text[keep - 1] != '\n') --keep;
  if (keep > 0) buffer.push(text, keep);
  portEXIT_CRITICAL(&outputProducerLock);
  uint32_t dropped = 0;
  for (size_t i = keep; i < len; ++i) if (text[i] == '\n') ++dropped;
  if (dropped) {
    if (usb) usb_lines_dropped += dropped;
    else ble_lines_dropped += dropped;
  }
}

void drainUsb() {
  if (!Serial) return;
  size_t room = min((size_t)max(0, Serial.availableForWrite()), OUTPUT_BYTES_PER_PASS);
  char chunk[OUT_CHUNK_BYTES];
  while (room > 0 && usb_out_buff.available() > 0) {
    size_t m = usb_out_buff.peek(chunk, min(room, sizeof(chunk)));
    size_t w = Serial.write((const uint8_t *)chunk, m);
    usb_out_buff.consume(w);
    usb_bytes_sent += w;
    room -= w;
    if (w < m) break;
  }
}

bool bleSessionReady() {
  return ble_subscribed && bleSessionChanges.load() == handledBleSessionChanges && ble.isSubscribed();
}

void drainBle() {
  if (!bleSessionReady()) return;
  if (!ble.writeReady()) return;
  size_t room = min((size_t)ble.writeAvailable(), OUTPUT_BYTES_PER_PASS);
  char chunk[OUT_CHUNK_BYTES];
  while (room > 0 && ble_out_buff.available() > 0 && bleSessionReady()) {
    size_t m = ble_out_buff.peek(chunk, min(room, sizeof(chunk)));
    size_t w = ble.writeNonBlocking((const uint8_t *)chunk, m);
    ble_out_buff.consume(w);
    ble_bytes_sent += w;
    if (w) bleSessionWrote = true;
    room -= w;
    if (w < m) break;
  }
}

void noteBleSessionEnd(bool disconnected) {
  portENTER_CRITICAL(&outputProducerLock);
  ble_subscribed = false;
  if (disconnected) ++blePeerDisconnects;
  ++bleSessionChanges;
  portEXIT_CRITICAL(&outputProducerLock);
}

// Poll from the foreground so session cleanup and notification submission share an owner.
void bleStart() {
  if (ble_on) return;
  if (bleShutdownIncomplete) {
    LOGE("BLE shutdown incomplete. Reboot before starting BLE.");
    return;
  }
  ble.setPumpMode(BLESerial::PumpMode::Polling);
  ble.setDiagnosticOutput(bleDiagnostics);
  ble.setOnClientDisconnect([](const std::string &, uint16_t) { noteBleSessionEnd(true); });
  ble.setOnSubscribeChanged([](bool subscribed) { if (!subscribed) noteBleSessionEnd(false); });
  static const BLESerial::Mode modes[4] = {BLESerial::Mode::Fast, BLESerial::Mode::LowPower, BLESerial::Mode::LongRange, BLESerial::Mode::Balanced};
  ble_on = ble.begin(modes[settings.ble_mode], settings.ble_name, BLESerial::Security::None);
  if (!ble_on) {
    bleShutdownIncomplete = NimBLEDevice::isInitialized();
    LOGE("BLESerial begin() failed");
    return;
  }
  strlcpy(activeBleName, settings.ble_name, sizeof(activeBleName));
  activeBlePower = BLE_PWR_AUTO;
  if (settings.ble_pwr != BLE_PWR_AUTO && NimBLEDevice::setPower(settings.ble_pwr, PWR_ALL)) {
    activeBlePower = settings.ble_pwr;
  }
}

const char *bleModeName(int mode) {
  static const char *const names[4] = {"Fast", "LowPower", "LongRange", "Balanced"};
  return names[mode & 3];
}

void discardBleInput(size_t limit) {
  uint8_t discarded[COMMAND_BYTES_PER_PASS];
  while (limit) {
    const int count = ble.read(discarded, min(limit, sizeof(discarded)));
    if (count <= 0) return;
    limit -= count;
  }
}

void clearBleSession() {
  portENTER_CRITICAL(&outputProducerLock);
  ble_subscribed = false;
  ble_out_buff.clear();
  ++telemetryStreams[1].generation;
  telemetryStreams[1].active = false;
  portEXIT_CRITICAL(&outputProducerLock);
  ble_lr.reset();
  pressureLinkDecimators[1] = {};
  discardBleInput(ble.getRxUsed());
  ble.discardPendingTx();
  bleSessionWrote = false;
}

void requestBleRecovery(uint32_t now) {
  blePeerClosing = true;
  blePeerCloseTimedOut = false;
  blePeerCloseAtMs = blePeerAttemptMs = now;
  clearBleSession();
  if (bleSessionChanges.load() != handledBleSessionChanges) return;
  if (!ble.disconnectClient()) {
    bleLastRecoveryError = "Peer disconnect request failed";
    LOGW("BLE %s. Retrying.", bleLastRecoveryError);
  }
}

void refreshBleSession(uint32_t now) {
  if (!ble_on) return;
  const bool subscribed = ble.isSubscribed();
  portENTER_CRITICAL(&outputProducerLock);
  const uint32_t changes = bleSessionChanges.load();
  const uint32_t disconnects = blePeerDisconnects;
  portEXIT_CRITICAL(&outputProducerLock);
  if (changes != handledBleSessionChanges || (ble_subscribed && !subscribed)) {
    handledBleSessionChanges = changes;
    const bool peerDisconnected = disconnects != handledBlePeerDisconnects;
    handledBlePeerDisconnects = disconnects;
    if (peerDisconnected) blePeerClosing = false;
    if (!peerDisconnected && !blePeerClosing && bleSessionWrote && ble.isConnected()) {
      // Notifications already accepted by the controller can outlive unsubscribe.
      requestBleRecovery(now);
    } else {
      clearBleSession();
    }
  }
  if (blePeerClosing) {
    if (!blePeerCloseTimedOut && now - blePeerCloseAtMs >= BLE_PEER_CLOSE_MS) {
      blePeerCloseTimedOut = true;
      bleLastRecoveryError = "Peer disconnect timed out";
      LOGW("BLE %s. Waiting for the connection to close.", bleLastRecoveryError);
    }
    if (now - blePeerAttemptMs >= BLE_PEER_RETRY_MS &&
        bleSessionChanges.load() == handledBleSessionChanges) {
      blePeerAttemptMs = now;
      ble.disconnectClient();
    }
  }
  portENTER_CRITICAL(&outputProducerLock);
  ble_subscribed = !blePeerClosing && bleSessionChanges.load() == changes && ble.isSubscribed();
  portEXIT_CRITICAL(&outputProducerLock);
  if (!bleSessionReady()) discardBleInput(COMMAND_BYTES_PER_PASS);
}

void checkBleProgress(uint32_t now) {
  static uint32_t previousBytes = 0, progressAtMs = 0, watchedSession = 0;
  static bool watching = false;
  const uint32_t sent = ble.getBytesTx();
  const bool queued = ble_out_buff.available() || ble.getTxUsed();
  const bool watch = bleSessionReady() && replyAction == ReplyAction::None && queued;
  if (!watch || !watching || sent != previousBytes || watchedSession != handledBleSessionChanges) {
    progressAtMs = now;
  } else if (now - progressAtMs >= BLE_STALL_MS) {
    ++ble_stall_disconnects;
    LOGW("BLE transmit stalled. Disconnecting the peer.");
    requestBleRecovery(now);
  }
  previousBytes = sent;
  watchedSession = handledBleSessionChanges;
  watching = watch;
}

// Stops the BLE serial link completely: a connected client is disconnected and the radio is switched off.
void bleStop() {
  if (!ble_on) return;
  clearBleSession();
  ble.end();
  ble_on = false;
  blePeerClosing = false;
  bleShutdownIncomplete = NimBLEDevice::isInitialized();
  if (bleShutdownIncomplete) LOGE("BLE host shutdown incomplete");
}

bool profileChangesRadio() {
  return settings.ble_en != ble_on ||
         (ble_on && (strcmp(activeBleName, settings.ble_name) != 0 ||
                     static_cast<uint8_t>(ble.getMode()) != settings.ble_mode ||
                     activeBlePower != settings.ble_pwr));
}

void applyProfileRadio() {
  profileRadio = {};
  if (bleShutdownIncomplete) {
    profileRadio = {"BLE host shutdown incomplete", false};
    return;
  }
  if (!settings.ble_en) return;

  bleStart();
  if (ble_on && activeBlePower == settings.ble_pwr) return;
  const char *failure = ble_on ? "BLE transmit power" : "BLE startup";
  bleStop();
  // Retry the radio parameters while honoring the profile's request for BLE.
  Settings fallback = settings;
  strlcpy(fallback.ble_name, BLE_NAME, sizeof(fallback.ble_name));
  fallback.ble_mode = BLE_MODE_DEFAULT;
  fallback.ble_pwr = BLE_PWR_AUTO;
  publishSettings(fallback);
  bleStart();
  profileRadio = {failure, ble_on};
  if (ble_on) LOGW("%s failed; BLE started with factory radio parameters", failure);
  else        LOGE("%s failed; BLE unavailable after retry", failure);
}

// ===================== BATTERY =====================

void recordBatteryFailure(const char *operation, uint8_t address, int error) {
  ++batteryGaugeFailures;
  batteryLastFailure = operation;
  batteryLastFailedRegister = address;
  batteryLastError = error;
  if (!batteryFaultActive) LOGW("MAX17048 %s failed at register 0x%02X (%d)", operation, address, error);
  batteryFaultActive = true;
}

bool externalPowerPresent() {
  if constexpr (VBUS_SENSE_PIN >= 0) return digitalRead(VBUS_SENSE_PIN) == HIGH;
  return false;
}

bool readGaugeWord(uint8_t address, uint16_t &value) {
  const uint16_t previousTimeout = Wire.getTimeOut();
  Wire.setTimeOut(GAUGE_I2C_TIMEOUT_MS);
  Wire.beginTransmission(MAX1704x_ADDRESS);
  const bool queued = Wire.write(address) == 1;
  const uint8_t status = Wire.endTransmission(!queued);
  const size_t count = queued && status == 0 ? Wire.requestFrom(uint8_t{MAX1704x_ADDRESS}, size_t{2}) : 0;
  const int high = count == 2 ? Wire.read() : -1;
  const int low = count == 2 ? Wire.read() : -1;
  Wire.setTimeOut(previousTimeout);
  if (high < 0 || low < 0) {
    recordBatteryFailure("read", address, status != 0 ? status : -1);
    return false;
  }
  value = (static_cast<uint16_t>(high) << 8) | static_cast<uint16_t>(low);
  return true;
}

bool writeGaugeWord(uint8_t address, uint16_t value) {
  const uint8_t bytes[] = {address, static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
  const uint16_t previousTimeout = Wire.getTimeOut();
  Wire.setTimeOut(GAUGE_I2C_TIMEOUT_MS);
  Wire.beginTransmission(MAX1704x_ADDRESS);
  const bool queued = Wire.write(bytes, sizeof(bytes)) == sizeof(bytes);
  const uint8_t status = Wire.endTransmission();
  Wire.setTimeOut(previousTimeout);
  if (queued && status == 0) return true;
  recordBatteryFailure("write", address, status != 0 ? status : -1);
  return false;
}

void invalidateBatterySample() {
  batterySampleValid = false;
  batteryLowTracking = false;
  batteryPercent = -1.0f;
  batteryVoltage = batteryChargeRate = NAN;
  updateOLED = true;
}

bool setGaugeSleep(bool sleep) {
  uint16_t config = 0;
  if (!readGaugeWord(MAX17043_CONFIG, config)) return false;
  if (sleep) {
    if (!writeGaugeWord(MAX17043_MODE, MAX17048_MODE_ENSLEEP) ||
        !writeGaugeWord(MAX17043_CONFIG, config | MAX17043_CONFIG_SLEEP)) return false;
  } else {
    if ((config & MAX17043_CONFIG_SLEEP) &&
        !writeGaugeWord(MAX17043_CONFIG, config & ~MAX17043_CONFIG_SLEEP)) return false;
    if (!writeGaugeWord(MAX17043_MODE, 0) || !writeGaugeWord(MAX17048_HIBRT, MAX17048_HIBRT_DISHIB)) return false;
  }
  if (!readGaugeWord(MAX17043_CONFIG, config)) return false;
  if (static_cast<bool>(config & MAX17043_CONFIG_SLEEP) == sleep) return true;
  recordBatteryFailure(sleep ? "verify sleep" : "verify wake", MAX17043_CONFIG, config);
  return false;
}

void initBatteryGauge() {
  invalidateBatterySample();
  batteryGaugeAttemptMs = millis();
  batteryGaugeInitialized = batteryGaugeSettling = false;
  uint16_t version = 0;
  if (!readGaugeWord(MAX17043_VERSION, version)) return;
  if ((version & 0xFFF0) != 0x0010) {
    recordBatteryFailure("identify", MAX17043_VERSION, version);
    return;
  }
  if (!setGaugeSleep(false)) return;
  batteryGaugeInitialized = batteryGaugeSettling = true;
  batteryGaugeReadyMs = millis();
  if (!batteryFaultActive) LOGI("MAX17048 battery gauge ready");
}

bool sampleBattery() {
  if (!batteryGaugeInitialized || (batteryGaugeSettling && millis() - batteryGaugeReadyMs < GAUGE_WAKE_SAMPLE_MS)) return false;
  batteryGaugeSettling = false;
  lastBatteryMs = millis();
  uint16_t voltage = 0, soc = 0, rate = 0;
  if (!readGaugeWord(MAX17043_VCELL, voltage) || !readGaugeWord(MAX17043_SOC, soc) ||
      !readGaugeWord(MAX17048_CRATE, rate)) {
    ++batterySampleErrors;
    invalidateBatterySample();
    batteryGaugeInitialized = false;
    batteryGaugeAttemptMs = millis();
    return false;
  }
  const float volts = voltage * 0.000078125f;
  if (volts < 2.5f || volts > 4.5f) {
    ++batterySampleErrors;
    invalidateBatterySample();
    return false;
  }
  if (batteryFaultActive) LOGI("MAX17048 sampling recovered");
  batteryFaultActive = false;
  batterySampleValid = true;
  batteryVoltage = volts;
  batteryPercent = min(soc / 256.0f, 100.0f);
  batteryChargeRate = static_cast<int16_t>(rate) * 0.208f;
  batterySampleMs = millis();
  return true;
}

bool serviceBatteryGauge(uint32_t now) {
  if (!batteryGaugeInitialized) {
    if (now - batteryGaugeAttemptMs >= GAUGE_RETRY_MS) initBatteryGauge();
    return false;
  }
  if (batteryGaugeSettling) {
    if (now - batteryGaugeReadyMs < GAUGE_WAKE_SAMPLE_MS) return false;
  } else if (now - lastBatteryMs < BATTERY_INTERVAL_MS) {
    return false;
  }
  sampleBattery();
  return true;
}

bool batteryStartupAllowed() {
  if (externalPowerPresent()) return true;
  if (!batterySampleValid || millis() - batterySampleMs > BATTERY_SAMPLE_MAX_GAP_MS) return !lowBatteryWakeLock;
  return lowBatteryWakeLock ? batteryVoltage >= BATTERY_RESTART_VOLT : batteryVoltage > BATTERY_SHUTDOWN_VOLT;
}

bool batteryNeedsShutdown(uint32_t now) {
  if (!batterySampleValid || now - batterySampleMs > BATTERY_SAMPLE_MAX_GAP_MS ||
      externalPowerPresent() || batteryVoltage > BATTERY_SHUTDOWN_VOLT) {
    batteryLowTracking = false;
    return false;
  }
  if (!batteryLowTracking || batterySampleMs - batteryLowLastMs > BATTERY_SAMPLE_MAX_GAP_MS) {
    batteryLowTracking = true;
    batteryLowSinceMs = batterySampleMs;
  }
  batteryLowLastMs = batterySampleMs;
  return batterySampleMs - batteryLowSinceMs >= BATTERY_SHUTDOWN_HOLD_MS;
}

bool pressureSampleFresh() {
  return pressureRunning && pressureSampleValid && micros() - pressureSampleUs <= 3 * P_RATE_INTERVAL_US(settings.p_rate);
}

// ===================== DISPLAYING =====================

// Pages are rendered from cached values. Send changed frames in short I²C
// bursts so pressure acquisition and the link queues can run between bursts.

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

void recordOledFailure(const char *operation, int status) {
  if (oledReady) LOGW("OLED %s failed (%d), retrying in the background", operation, status);
  ++oledFailures;
  lastOledOperation = operation;
  lastOledError = status;
  oledReady = false;
  oledAttemptMs = millis();
  oledWindowPending = false;
  oledFrameOffset = OLED_FRAME_BYTES;
}

bool sendOledBytes(const char *operation, uint8_t control, const uint8_t *bytes, size_t length) {
  const uint32_t startedUs = micros();
  const uint16_t previousTimeout = Wire.getTimeOut();
  Wire.setTimeOut(OLED_I2C_TIMEOUT_MS);
  Wire.beginTransmission(OLED_ADDR);
  const bool controlQueued = Wire.write(control) == 1;
  const bool bytesQueued = Wire.write(bytes, length) == length;
  const uint8_t status = Wire.endTransmission();
  Wire.setTimeOut(previousTimeout);
  oledServiceMaxUs = max(oledServiceMaxUs, (uint32_t)(micros() - startedUs));
  if (controlQueued && bytesQueued && status == 0) return true;
  recordOledFailure(operation, status != 0 ? status : -1);
  return false;
}

void queueOledFrame() {
  oledFrameOffset = 0;
  oledWindowPending = true;
}

void serviceOledFrame() {
  if (!oledReady || !oledEnabled) return;
  if (oledWindowPending) {
    constexpr uint8_t window[] = {
      SSD1306_COLUMNADDR, 0, OLED_SCREEN_WIDTH - 1, SSD1306_PAGEADDR, 0, OLED_SCREEN_HEIGHT / 8 - 1
    };
    if (sendOledBytes("address window", 0x00, window, sizeof(window))) oledWindowPending = false;
  } else if (oledFrameOffset < OLED_FRAME_BYTES) {
    const size_t count = min(OLED_CHUNK_BYTES, OLED_FRAME_BYTES - oledFrameOffset);
    if (sendOledBytes("frame data", 0x40, display.getBuffer() + oledFrameOffset, count)) oledFrameOffset += count;
  }
}

void applyOledContrast() {
  const uint8_t contrast[] = {SSD1306_SETCONTRAST, settings.oled_contrast};
  sendOledBytes("contrast", 0x00, contrast, sizeof(contrast));
}

bool writeOledPower(bool on) {
  if (on) {
    constexpr uint8_t commands[] = {SSD1306_CHARGEPUMP, 0x14, SSD1306_DISPLAYON};
    return sendOledBytes("display and charge pump on", 0x00, commands, sizeof(commands));
  }

  oledWindowPending = false;
  oledFrameOffset = OLED_FRAME_BYTES;
  constexpr uint8_t commands[] = {SSD1306_DISPLAYOFF, SSD1306_CHARGEPUMP, 0x10};
  return sendOledBytes("display and charge pump off", 0x00, commands, sizeof(commands));
}

void setOledPower(Print &output, bool on) {
  const bool changed = oledEnabled != on;
  oledEnabled = on;
  if (oledReady && changed) {
    if (on) applyOledContrast();
    if (oledReady && writeOledPower(on) && on) {
      displayContent = 0;
      if (screenMode == SCREEN_BATTERY) drawBatteryScreen();
      else drawStatusScreen();
    }
  }
  if (!oledReady) {
    replyLine(output, LOG_LEVEL_WARN, "OLED unavailable, display %s when it recovers", on ? "enabled" : "disabled");
    return;
  }
  replyLine(output, LOG_LEVEL_INFO, "OLED %s", on ? "on" : "off");
}

bool initOLED() {
  oledAttemptMs = millis();
  const uint16_t previousTimeout = Wire.getTimeOut();
  Wire.setTimeOut(OLED_I2C_TIMEOUT_MS);
  Wire.beginTransmission(OLED_ADDR);
  const uint8_t status = Wire.endTransmission();
  const bool initialized = status == 0 && display.beginOnSharedBus(Wire.getClock());
  Wire.setTimeOut(previousTimeout);
  if (!initialized) {
    recordOledFailure("initialization", status != 0 ? status : -1);
    return false;
  }

  display.setRotation(2);
  const uint8_t commands[] = {SSD1306_MEMORYMODE, 0, SSD1306_SETCONTRAST, settings.oled_contrast};
  if (!sendOledBytes("display setup", 0x00, commands, sizeof(commands))) return false;
  if (!oledEnabled && !writeOledPower(false)) return false;
  display.clearDisplay();
  displayContent = 0;
  updateOLED = true;
  return true;
}

bool batteryDisplayFresh() {
  return batterySampleValid && millis() - batterySampleMs <= BATTERY_SAMPLE_MAX_GAP_MS;
}

// Draw battery % in the top-right corner.
void drawBatteryPercent() {
  if (!batteryDisplayFresh()) return;
  char buf[8];
  snprintf(buf, sizeof(buf), "%d%%", (int)(batteryPercent + 0.5f));
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(buf, 0, 0, &x1, &y1, &w, &h);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(OLED_SCREEN_WIDTH - w, 0);
  display.print(buf);
}

// Display a message on the OLED screen.
// Not used during runtime measurement updates.
void oledMessage(const String &line1,
                 const String &line2 = "",
                 const String &line3 = "",
                 bool showBattery = true) {
  if (!oledReady || !oledEnabled) return;
  displayContent = 0;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(line1);
  if (line2.length()) display.println(line2);
  if (line3.length()) display.println(line3);
  if (showBattery) drawBatteryPercent();
  queueOledFrame();
}

// Preserve the notice during an existing setup or calibration pause.
void holdOledMessage(uint32_t durationMs) {
  const uint32_t startMs = millis();
  while (oledReady && oledEnabled && oledFrameOffset < OLED_FRAME_BYTES) {
    if (millis() - startMs >= durationMs) return;
    serviceOledFrame();
    delay(1);
  }
  const uint32_t elapsedMs = millis() - startMs;
  if (elapsedMs < durationMs) delay(durationMs - elapsedMs);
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

// Battery screen: charge boxes (discharge left, charge right), rate, battery icon, percent and voltage
void drawBatteryScreen() {
  static int lastPct = -2, lastVolt = -2, lastRate = -9999;
  const bool fresh = batteryDisplayFresh();
  const int pct  = fresh ? (int)(batteryPercent + 0.5f) : batterySampleValid ? -2 : -1;
  const int volt = fresh ? (int)(batteryVoltage * 100.0f + 0.5f) : -1;
  const int rate = fresh ? (int)roundf(batteryChargeRate * 10.0f) : -9999;
  if (displayContent == 2 && pct == lastPct && volt == lastVolt && rate == lastRate) return;   // nothing new to show
  lastPct = pct; lastVolt = volt; lastRate = rate;
  displayContent = 2;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  drawBatteryIndicator(BAT_X, BAT_Y, fresh ? batteryPercent : 0.0f);
  drawChargingIndicator(CHRG_X, CHRG_Y, BAT_W / 2, BAT_H - 2, fresh ? batteryChargeRate : 0.0f, 10.0f);
  display.setCursor(BAT_X + BAT_W + 4, CHRG_Y + 3);
  if (rate != -9999) { display.print(batteryChargeRate, 1); display.print("%/hr"); }
  else               { display.print("rate n/a"); }
  display.setCursor(BAT_X + BAT_W + 4, BAT_Y + 4);
  if (pct >= 0) { display.print(pct); display.print("% "); }
  if (volt >= 0) { display.print(batteryVoltage, 2); display.print("V"); }
  if (!fresh) display.print(batterySampleValid ? "bat stale" : "bat n/a");
  queueOledFrame();
}

// Status screen (128 x 32, text size 1 is 21 characters wide):
//   mode, run state and battery percent in the first row, the audio route in the second row, then either the data and
//   Bluetooth state (rows 3 and 4) or, while the pressure is measured, the pressure in large digits (rows 3 and 4).
struct StatusFrame { char head[24]; char line1[24]; char line2[24]; char line3[24]; char big[16]; char pct[8]; };

void drawStatusScreen() {
  static StatusFrame last = {};
  StatusFrame f = {};
  const char *modeText = (appMode == APP_MODE_STETHOSCOPE) ? "Audio" : (appMode == APP_MODE_PRESSURE) ? "Pressure" :
                         (appMode == APP_MODE_BOTH) ? "Both" : (appMode == APP_MODE_OFF) ? "Off" : "No sensors";
  const bool active = (appMode != APP_MODE_OFF && appMode != APP_MODE_UNAVAILABLE);
  snprintf(f.head, sizeof(f.head), "%s%s", modeText, !active ? "" : measurement_running ? " RUN" : " STOP");
  if (batteryDisplayFresh()) snprintf(f.pct, sizeof(f.pct), "%d%%", (int)(batteryPercent + 0.5f));

  if (appMode == APP_MODE_STETHOSCOPE || appMode == APP_MODE_BOTH)
    snprintf(f.line1, sizeof(f.line1), "%s>L%u %ukHz N%u", inputName(settings.in_src), settings.out_line, settings.fs_khz, settings.nc_mode);
  else if (appMode == APP_MODE_PRESSURE) snprintf(f.line1, sizeof(f.line1), "Low-pass %s", settings.p_lp_en ? "on" : "off");
  else if (appMode == APP_MODE_OFF)      snprintf(f.line1, sizeof(f.line1), "Audio, pressure off");
  else                                   snprintf(f.line1, sizeof(f.line1), "Check sensors");
  if (pressureRunning && pressureErrActive && pressureEpisodeBad > 0) snprintf(f.line1, sizeof(f.line1), "Pressure sensor error");   // bad readings, details in the log and the i command

  if (pressureRunning) {
    const bool fresh = pressureSampleFresh();
    if (fresh && !(pressureErrActive && pressureEpisodeBad > 0))
      snprintf(f.big, sizeof(f.big), "%.1f mmHg", pressure_mmHg);
    else
      snprintf(f.line2, sizeof(f.line2), "%s", pressureSampleValid && !fresh
               ? "Pressure stale" : "Pressure unavailable");
  } else {
    const bool dataUsb = data_reporting && (settings.data_out & DATA_OUT_USB), dataBle = data_reporting && ble_on && (settings.data_out & DATA_OUT_BLE);
    snprintf(f.line2, sizeof(f.line2), "Data %s%s%s", (dataUsb || dataBle) ? "" : "off", dataUsb ? "USB " : "", dataBle ? "BLE" : "");
    if (batteryDisplayFresh() && batteryPercent < BATTERY_LOW_PERCENT) snprintf(f.line3, sizeof(f.line3), "LOW BATTERY");
    else snprintf(f.line3, sizeof(f.line3), "BLE %s", !ble_on ? "off" : ble_subscribed ? "streaming" : ble.isConnected() ? "connected" : "advertising");
  }

  if (displayContent == 1 && memcmp(&f, &last, sizeof(f)) == 0) return;      // nothing new to show
  last = f;
  displayContent = 1;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print(f.head);
  if (f.pct[0]) {
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds(f.pct, 0, 0, &x1, &y1, &w, &h);
    display.setCursor(OLED_SCREEN_WIDTH - w, 0);
    display.print(f.pct);
  }
  display.setCursor(0, 8);
  display.print(f.line1);
  if (f.big[0]) {
    display.setTextSize(2);
    display.setCursor(0, 16);
    display.print(f.big);
  } else {
    display.setCursor(0, 16);
    display.print(f.line2);
    display.setCursor(0, 24);
    display.print(f.line3);
  }
  queueOledFrame();
}

void serviceOled(uint32_t nowMs) {
  const bool sleeping = replyAction == ReplyAction::Sleep;
  if (!oledReady) {
    if (replyAction == ReplyAction::None && nowMs - oledAttemptMs >= OLED_RETRY_MS) {
      oledReady = initOLED();
      if (oledReady) LOGI("OLED ready");
    }
    return;
  }
  if (!oledEnabled) return;
  if (!sleeping && !(button_state == LOW && button_long_shown) &&
      oledFrameOffset == OLED_FRAME_BYTES && nowMs - lastOledMs >= OLED_INTERVAL_MS) {
    lastOledMs = nowMs;
    static bool previousBatteryFresh = false;
    static bool previousPressureFresh = false;
    const bool batteryFresh = batteryDisplayFresh();
    const bool pressureFresh = pressureSampleFresh();
    if (updateOLED || batteryFresh != previousBatteryFresh || pressureFresh != previousPressureFresh) {
      updateOLED = false;
      if (screenMode == SCREEN_BATTERY) drawBatteryScreen();
      else drawStatusScreen();
    }
    previousBatteryFresh = batteryFresh;
    previousPressureFresh = pressureFresh;
  }
  serviceOledFrame();
}

// ===================== ES8388 AUDIO (codec, I2S, routing, audio task, run control) =====================

bool codecWrite(int what, int value) {
  for (int attempt = 0; attempt < 3; attempt++) {
    const bool ok = (what == CODEC_MUTE)   ? audioBoard.setMute(value != 0) :
                    (what == CODEC_VOLUME) ? audioBoard.setVolume(value)    : audioBoard.setInputVolume(value);
    if (ok) return true;
    lastCodecOperation = what;
    lastCodecRegister = -1;
    lastCodecStatus = -1; // The audio driver returns a boolean for these operations.
    codec_i2c_errors = codec_i2c_errors + 1;
    delay(2);
  }
  LOGW("ES8388 write failed 3 times (item %d, value %d)", what, value);
  return false;
}

// Vol values that correspond exactly to each of the 9 discrete gain indices.
// Using these avoids asymmetric jumps when stepping up vs. down.
static const int inputVolLevels[9] = {0, 13, 25, 38, 50, 63, 75, 88, 100};

int inputGainIndex(int volSetting) {
  int vol = (int)clampf((float)volSetting, 0.0f, 100.0f);
  return (vol * 8) / 100;
}

void getInputGainInfo(int volSetting, int &idx, int &db, int &factor) {
  static const int dbTable[9] = {0, 3, 6, 9, 12, 15, 18, 21, 24};
  static const int factorTable[9] = {1, 2, 4, 8, 16, 32, 64, 128, 256};

  idx = inputGainIndex(volSetting);
  db = dbTable[idx];
  factor = factorTable[idx];
}

void getOutputGainInfo(int volSetting, int &regValue, float &db, float &factor) {
  int vol = (int)clampf((float)volSetting, 0.0f, 100.0f);

  // arduino-audio-driver default for ES8388 is volume hack 1:
  // register value = volume/3 for analog output volume regs.
  regValue = vol / 3;

  // ES8388 DAC Control 24/25/26/27: -45 dB + 1.5 dB per step.
  db = -45.0f + (1.5f * (float)regValue);
  factor = powf(10.0f, db / 20.0f);
}

bool initES8388() {
  if (!codecPinsConfigured) {
    codecPins.addI2C(
      audio_driver::PinFunction::CODEC,
      MY_I2C_SCL,
      MY_I2C_SDA,
      MY_ES8388ADDR,
      I2C_DEFAULT_HZ,  // DriverPins leaves the shared controller under firmware control.
      Wire,
      false
    );

    codecPins.addI2S(
      audio_driver::PinFunction::CODEC, // Codec
      MY_I2S_MCLK,                      // Master Clock
      MY_I2S_BCLK,                      // Bit Clock
      MY_I2S_LRCLK,                     // Left/Right Clock
      MY_I2S_DATA_TX,                   // Data out of the ESP32 (to codec DSDIN)
      MY_I2S_DATA_RX                    // Data in of the ESP32 (from codec ASDOUT)
    );
    codecPinsConfigured = true;
  }

  audio_driver::CodecConfig cfg;
  cfg.output_device = DAC_OUTPUT_LINE2;   // the lines are set by applyRouting() after init
  cfg.input_device  = ADC_INPUT_LINE1;
  cfg.i2s.bits      = AUDIO_BIT_DEPTH;
  cfg.i2s.rate      = (HW_KHZ(settings.fs_khz) == 8) ? RATE_8K : (HW_KHZ(settings.fs_khz) == 32) ? RATE_32K : (HW_KHZ(settings.fs_khz) == 48) ? RATE_48K : RATE_16K;   // enum of the codec driver, not Hz; the ES8388 setup does not depend on it
  cfg.i2s.channels  = AUDIO_NUM_CHANNELS;
  cfg.i2s.fmt       = I2S_NORMAL;
  cfg.i2s.mode      = MODE_SLAVE;

  if (!audioBoard.begin(cfg)) {
    LOGE("ES8388 init failed");
    return false;
  }

  codec_out_vol = codec_in_vol = -1;
  if (!codecWrite(CODEC_VOLUME, settings.out_vol) || !codecWrite(CODEC_IN_VOLUME, settings.in_vol)) {
    audioBoard.end();
    return false;
  }
  codec_out_vol = settings.out_vol;
  codec_in_vol = settings.in_vol;

  LOGI("ES8388 configured");
  return true;
}

// Creates the I2S channels: master, full duplex, Philips (I2S) format, 16 bit stereo, MCLK = 256 * fs, the ESP32 generates
// MCLK, BCLK and WS and the codec follows (slave). The channels are created stopped; the audio task enables them.
bool initI2SDriver() {
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_PORT, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num        = AUDIO_DMA_BUF_COUNT;
  chan_cfg.dma_frame_num       = AUDIO_DMA_BUF_LEN;
  chan_cfg.auto_clear_after_cb = true;             // send zeros when there is no data to send

  esp_err_t err = i2s_new_channel(&chan_cfg, &i2s_tx, &i2s_rx);
  if (err != ESP_OK) {
    LOGE("i2s_new_channel failed: %d", err);
    return false;
  }

  i2s_std_config_t std_cfg = {
    .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG((uint32_t)HW_KHZ(settings.fs_khz) * 1000),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(AUDIO_I2S_DATA_BITS, I2S_SLOT_MODE_STEREO),
    .gpio_cfg = {
      .mclk = (gpio_num_t)MY_I2S_MCLK,
      .bclk = (gpio_num_t)MY_I2S_BCLK,
      .ws   = (gpio_num_t)MY_I2S_LRCLK,
      .dout = (gpio_num_t)MY_I2S_DATA_TX,
      .din  = (gpio_num_t)MY_I2S_DATA_RX,
      .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
    },
  };
  // Same configuration on both channels of one port: the driver makes them a full duplex pair sharing the clocks
  err = i2s_channel_init_std_mode(i2s_tx, &std_cfg);
  if (err == ESP_OK) err = i2s_channel_init_std_mode(i2s_rx, &std_cfg);
  if (err != ESP_OK) {
    LOGE("i2s_channel_init_std_mode failed: %d", err);
    i2s_del_channel(i2s_tx);
    i2s_del_channel(i2s_rx);
    i2s_tx = i2s_rx = nullptr;
    return false;
  }

  i2s_fs_khz = HW_KHZ(settings.fs_khz);
  return true;
}

// Selects the codec input line and output line from the settings and applies the input source and the subtraction mode.
// Only acts when something changed. The output is faded out before and faded in after the change; if the codec input
// or output was changed it is held at zero while the input settles.
bool applyRouting() {
  if (!audioInitialized) return true;
  const uint8_t adcSel   = (settings.in_src == IN_SRC_LINE2) ? ES8388_ADC_SEL_LINE2 : ES8388_ADC_SEL_LINE1;
  const uint8_t dacPower = (settings.out_line == 1)         ? ES8388_DAC_PWR_LINE1 : ES8388_DAC_PWR_LINE2;
  const bool codecChange  = (adcSel != codec_adc_sel || dacPower != codec_dac_power);
  const bool sourceChange = (settings.in_src != applied_in_src || settings.nc_mode != applied_nc_mode);
  if (!codecChange && !sourceChange) return true;
  const bool running = audio_running;              // the codec is unmuted while the audio runs
  audioQuiet(true, 0);
  if (codecChange) {
    if (running && !codecWrite(CODEC_MUTE, 1)) return false;
    const uint8_t regs[2][2] = {{ES8388_ADCCONTROL2_REG, adcSel}, {ES8388_DACPOWER_REG, dacPower}};
    uint8_t *const written[2] = {&codec_adc_sel, &codec_dac_power};   // what is in the codec, only updated after a successful write
    for (int r = 0; r < 2; r++) {
      if (*written[r] == regs[r][1]) continue;
      int err = -1;
      for (int attempt = 0; attempt < 3 && err != 0; attempt++) {
        Wire.beginTransmission(MY_ES8388ADDR);
        Wire.write(regs[r][0]);
        Wire.write(regs[r][1]);
        err = Wire.endTransmission();
        if (err != 0) {
          ++codec_i2c_errors;
          lastCodecRegister = regs[r][0];
          lastCodecStatus = err;
          delay(2);
        }
      }
      if (err != 0) {
        LOGE("ES8388 register 0x%02X write failed (endTransmission %d)", regs[r][0], err);
        return false;
      }
      *written[r] = regs[r][1];
    }
    if (running && !codecWrite(CODEC_MUTE, 0)) return false;
  }
  applied_in_src  = settings.in_src;
  applied_nc_mode = settings.nc_mode;
  audioQuiet(false, codecChange ? AUDIO_SETTLE_MS : 0);
  return true;
}

// Runs on its own core 1 task so that commands, display, battery and pressure can not stall the audio.
// The task owns the I2S driver while it runs. The main loop only sets audio_run_req / audio_task_exit and
// waits for audio_running, and it is the only one that talks to the codec and the OLED over I2C.
//
// HOW THE AUDIO IS PROCESSED
// The codec delivers the sound as numbers: fs samples per second (8, 16, 32 or 48 kHz, R command, 16 kHz by default),
// 16 bit (-32768 .. +32767), left and right channel alternating (L, R, L, R, ...). The task works on blocks of
// AUDIO_BLOCK_FRAMES = 256 frames (16 ms at 16 kHz) at a time. For every block it does the following, in this order:
//
//   codec ADC --> [1 SIMULATION] --> [2 FILTERS AND GAIN] --> [3 SUBTRACTION] --+--> [5 CLIP] --> codec DAC
//                  (only a3, a4)     high-pass, gain, low-pass    R - g * L + b  |    to 16 bit    (headphone)
//                                                                               +--> [4 DATA LINE] --> USB / BLE
//
//   1  SIMULATION    replaces the microphone samples by calculated tones and noise (input a3 and a4)
//   1b 1c ALIAS FILTER, INPUT DECIMATION  R1, R2, R4: codec runs at 8 kHz, low-pass (AA) and keep every D-th frame;
//                    sections 2 to 4 then run at the effective rate fs, the DAC gets each frame D times
//   2  FILTERS+GAIN  high-pass, software gain, low-pass, separately for left and right channel
//   3  SUBTRACTION   optional (N1, N2): removes what the left microphone (background noise) hears from the right
//                    (stethoscope) microphone: result = right - Ng * left + Nb
//   4  DATA LINE     each link selects its own frames for text telemetry, "left,right" or only the result with N1, to USB and/or BLE (z command)
//   5  CLIP + PLAY   limits the result to 16 bit and gives it to the DAC, this is what you hear
//   6  FADE          ramps the output down and up around a start, a stop or a change, so it does not click
//
// The settings are copied at the start of each block, so a command never changes them in the middle of a block.
void audioTask(void *) {
  static int16_t buf[AUDIO_BLOCK_FRAMES * 2];
  FrameDecimator telemetryDecimators[2], playbackDecimator;
  uint32_t pressureSeen[2] = {};
  uint32_t audioStreamGeneration[2] = {};
  int32_t holdL = 0, holdR = 0;                   // last kept output frame, held by LH (section 5)
  uint8_t lastFsKhz = 0;                          // sample rate the tone coefficients were calculated for
  float fadeGain = 0.0f;                          // gain applied to the output (section 6)
  int32_t settleLeft = 0;                         // frames the output is still held at zero (section 6)
  uint32_t lastReadUs = 0;
  size_t carry = 0;                               // bytes of an incomplete frame left over from the previous read
  static char telemetryBlocks[2][AUDIO_BLOCK_FRAMES * 24 + 48]; // One batch per link, with room for one pressure suffix.

  // Memory of the tone generators (see section 1 below)
  float lc = 1.0f, ls = 0.0f, lx = 0.0f, ly = 0.0f;   // left tone:  c = cos(w), s = sin(w), current point (x, y) of the rotation
  float rc = 1.0f, rs = 0.0f, rx = 0.0f, ry = 0.0f;   // right tone: same for the right channel
  float lastLHz = 0.0f, lastRHz = 0.0f;
  uint16_t lastLAmp = 0xFFFF, lastRAmp = 0xFFFF;
  uint32_t rng = 2463534242UL;                        // state of the noise generator
  Settings cfg = settings;                            // settings used for the current block (copied at the start of each block)
  float hpA = hpAlpha, lpA = lpAlpha;                 // filter coefficients that belong to cfg
  AaCoef aa = aaCoef;                                 // alias filter coefficients that belong to cfg

  while (!audio_task_exit) {
    if (!audio_run_req) {                         // idle
      if (audio_running) {                        // stop: BCLK and WS stop, MCLK keeps running
        i2s_channel_disable(i2s_rx);
        i2s_channel_disable(i2s_tx);
        audio_running = false;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    if (!audio_running) {                         // start: the transmit buffers send zeros until the first block is written
      if (i2s_channel_enable(i2s_tx) != ESP_OK || i2s_channel_enable(i2s_rx) != ESP_OK) {
        i2s_channel_disable(i2s_rx);              // only the one that was enabled accepts this, the other call fails harmlessly
        i2s_channel_disable(i2s_tx);
        audio_read_errors = audio_read_errors + 1;
        vTaskDelay(pdMS_TO_TICKS(10));
        continue;
      }
      resetAudioFilterState();
      for (auto &decimator : telemetryDecimators) decimator = {};
      playbackDecimator = {};
      pressureSeen[0] = pressureSeen[1] = snapshotPressureTelemetry().sequence;
      holdL = holdR = 0;
      lastReadUs = 0;
      carry = 0;
      fadeGain = 0.0f;                            // every start is silent until the main loop asks for the fade in
      settleLeft = 0;
      audio_fade_level = 0.0f;
      audio_running = true;
    }

    // Read behind the bytes of an incomplete frame (a read that timed out can end inside a frame). Left and right
    // samples must stay paired, so the leftover bytes are kept and completed by the next read.
    size_t bytesRead = 0;
    esp_err_t r = i2s_channel_read(i2s_rx, ((uint8_t *)buf) + carry, sizeof(buf) - carry, &bytesRead, 100);
    bytesRead += carry;
    const size_t wholeBytes = bytesRead & ~(size_t)3;           // complete frames: 4 bytes = one left and one right sample
    carry = bytesRead - wholeBytes;
    if (r != ESP_OK) {
      lastAudioReadError = r;
      ++audio_read_errors;
    }
    if (wholeBytes == 0) continue;
    bytesRead = wholeBytes;

    const uint32_t t0 = micros();
    if (lastReadUs != 0 && (t0 - lastReadUs) > audio_gap_us_max) audio_gap_us_max = t0 - lastReadUs;
    lastReadUs = t0;

    // Settings and filter coefficients for this block: a copy that is complete (see settings_version). If a command is
    // just changing them, the copy of the previous block is used for this block and the new values come with the next one.
    const auto streams = snapshotTelemetry();
    const uint32_t versionBefore = settings_version;
    if ((versionBefore & 1U) == 0U) {
      const Settings latest = settings;
      const float latestHp = hpAlpha, latestLp = lpAlpha;
      const AaCoef latestAa = aaCoef;
      __sync_synchronize();
      if (settings_version == versionBefore) { cfg = latest; hpA = latestHp; lpA = latestLp; aa = latestAa; }
    }
    // Sample rates: the codec and the I2S port run at hw (at least 8 kHz). The processing runs at the effective rate fs;
    // for R1, R2 and R4 only every D-th frame is kept (INPUT DECIMATION below), D = hw / fs = 8, 4, 2, else 1.
    const int   D = HW_KHZ(cfg.fs_khz) / cfg.fs_khz;
    const float hwHz = HW_KHZ(cfg.fs_khz) * 1000.0f;
    const bool  lhActive = cfg.aud_dec && cfg.playback_decim > 1;
    const bool  aaActive = cfg.aa_en && (cfg.in_src >= IN_SRC_TONES || D > 1);   // alias filter runs on simulated input at every rate, on real input only when decimating
    const bool bypass = cfg.nc_mode == 0 && !cfg.hp_en && !cfg.lp_en && fabsf(cfg.sw_gain - 1.0f) < 0.0001f && D == 1 && !aaActive && cfg.q_bits == 16 && !lhActive;   // nothing to calculate: sections 1b to 3 and 5 are skipped
    const bool bothEars = (cfg.nc_mode == 1);     // N1: the result is played in both ears
    const float fadeTarget = audio_fade_target;
    if (audio_resettle) {                         // hold the output at zero while the input settles, then fade in
      audio_resettle = false;
      fadeGain = 0.0f;
      settleLeft = (int32_t)(audio_settle_ms * hwHz / 1000.0f);
    }
    const bool report = data_reporting && settleLeft <= 0 && fadeTarget > 0.0f;   // no data while the output is silent (start, change)
    const int sampleCount = bytesRead / sizeof(int16_t);

    // ==================================================================================================================
    // SECTION 1: SIMULATED INPUT (only when the input source is a3 or a4)
    //
    // This replaces the samples that came from the microphones by calculated signals. It is used to test the
    // filters, the data output and the subtraction without a microphone.
    //
    // Tones: a sine wave is calculated without a sine function for every sample. A point (x, y) is rotated around
    // the origin by a small angle w for every sample, w = 2 * pi * f / fs (f = tone frequency, fs = sample rate).
    // The height of the point, y, is the sine wave, its distance from the origin is the amplitude:
    //
    //      x_new = c * x - s * y          c = cos(w), s = sin(w), calculated once when the frequency is set
    //      y_new = s * x + c * y          y is the output sample
    //
    // That is 4 multiplications and 2 additions per sample. Rounding errors slowly change the distance from the
    // origin, so once per block the point is scaled back to the amplitude.
    //
    // Noise (a4 only): the xorshift generator turns a 32 bit number into the next number of a long pseudo random
    // sequence with 3 shifts and 3 exclusive-or operations. The number is scaled to +-noise amplitude (white
    // noise: all frequencies equally strong). The same noise value is added to the left and the right channel,
    // like background noise that reaches both microphones, so the subtraction (section 3) can remove it.
    //
    // Left and right tone are written into buf as 16 bit samples, the same format the codec delivers.
    // ==================================================================================================================
    if (cfg.in_src >= IN_SRC_TONES) {
      const bool fsChanged = (HW_KHZ(cfg.fs_khz) != lastFsKhz);         // the angle per sample depends on the codec rate hw (the generator is an ideal sampler at hw)
      lastFsKhz = HW_KHZ(cfg.fs_khz);
      if (fsChanged || cfg.tone_l_hz != lastLHz || cfg.tone_l_amp != lastLAmp) {      // new left tone: coefficients and start state
        lastLHz = cfg.tone_l_hz; lastLAmp = cfg.tone_l_amp;
        lc = cosf(2.0f * PI * lastLHz / hwHz); ls = sinf(2.0f * PI * lastLHz / hwHz);
        lx = lastLAmp; ly = 0.0f;
      } else if (lastLAmp != 0) {                                         // keep the radius at the amplitude
        const float k = lastLAmp / sqrtf(lx * lx + ly * ly); lx *= k; ly *= k;
      }
      if (fsChanged || cfg.tone_r_hz != lastRHz || cfg.tone_r_amp != lastRAmp) {
        lastRHz = cfg.tone_r_hz; lastRAmp = cfg.tone_r_amp;
        rc = cosf(2.0f * PI * lastRHz / hwHz); rs = sinf(2.0f * PI * lastRHz / hwHz);
        rx = lastRAmp; ry = 0.0f;
      } else if (lastRAmp != 0) {
        const float k = lastRAmp / sqrtf(rx * rx + ry * ry); rx *= k; ry *= k;
      }
      const float noiseScale = (cfg.in_src == IN_SRC_TONES_NOISE) ? cfg.noise_amp * (1.0f / 2147483648.0f) : 0.0f;
      for (int i = 0; i + 1 < sampleCount; i += 2) {
        const float lxn = lc * lx - ls * ly; ly = ls * lx + lc * ly; lx = lxn;
        const float rxn = rc * rx - rs * ry; ry = rs * rx + rc * ry; rx = rxn;
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        const float noise = (int32_t)rng * noiseScale;
        buf[i]     = (int16_t)fminf(fmaxf(ly + noise, -32768.0f), 32767.0f);
        buf[i + 1] = (int16_t)fminf(fmaxf(ry + noise, -32768.0f), 32767.0f);
      }
    }

    // The block is processed in separate loops, one per section. Which sections run is decided once per block (the
    // if statements around the loops), so the loops themselves contain no tests of the settings and the compiler can keep
    // the filter memory in registers while it runs through the block. chL / chR hold the samples as floats while the
    // filters work on them, intL / intR the rounded results (static: too big for the stack of the task).
    static float   chL[AUDIO_BLOCK_FRAMES], chR[AUDIO_BLOCK_FRAMES];
    static int32_t intL[AUDIO_BLOCK_FRAMES], intR[AUDIO_BLOCK_FRAMES];
    const int hwFrames = sampleCount / 2;         // one frame = one left and one right sample, at the codec rate hw
    const int frames   = hwFrames / D;            // frames after the input decimation, at the effective rate fs (sections 2 to 4)
    const int playbackFirst = playbackDecimator.firstDue(cfg.playback_decim, lhActive, frames);
    int32_t peakL = 0, peakR = 0;                 // input level of this block, shown by the i command to set the input gain (Gi)
    uint32_t clippedFrames = 0;                   // input frames at full scale
    int32_t  sumL = 0, sumR = 0;                  // noise statistics of this block (see below), the sums of squares need 64 bit
    int64_t  sqL = 0, sqR = 0;
    const bool noiseOn = cfg.in_src < IN_SRC_TONES && settleLeft <= 0;   // real microphone input, not while the input settles
    uint32_t clippedOut = 0;                      // output samples that had to be limited to 16 bit

    // ==================================================================================================================
    // INPUT LEVEL METER: largest absolute sample and number of frames with a sample at full scale (+-32767), measured on
    // the input before the filters, at the codec rate hw. A signal at full scale is clipped by the codec and can not be
    // repaired by software. The samples are also converted to float for the filters.
    // ==================================================================================================================
    for (int f = 0; f < hwFrames; f++) {
      const int32_t l = buf[2 * f], r = buf[2 * f + 1];
      const int32_t absL = (l < 0) ? -l : l, absR = (r < 0) ? -r : r;
      if (absL > peakL) peakL = absL;
      if (absR > peakR) peakR = absR;
      if (absL >= 32767 || absR >= 32767) clippedFrames = clippedFrames + 1;
      chL[f] = (float)l;
      chR[f] = (float)r;
      sumL += l; sumR += r;                       // INPUT NOISE (shown by i): n, sum x and sum x^2 per channel, at the codec rate hw,
      sqL += l * l; sqR += r * r;                 // before the alias filter and decimation. l * l < 2^30 fits in 32 bit; two multiply-adds per channel.
    }
    if (noiseOn && hwFrames > 0) {                // once per block
      portENTER_CRITICAL(&noise_mux);
      noise_n += hwFrames;
      noise_sum[0] += sumL; noise_sum[1] += sumR;
      noise_sumsq[0] += sqL; noise_sumsq[1] += sqR;
      portEXIT_CRITICAL(&noise_mux);
    }

    // ==================================================================================================================
    // SECTION 1b: ALIAS FILTER and SECTION 1c: INPUT DECIMATION (R1, R2, R4)
    //
    // The codec cannot run below 8 kHz, so for an effective rate fs below 8 kHz the codec runs at hw = 8 kHz and only
    // every D-th frame is kept (D = hw / fs = 8, 4 or 2): the rest of the chain runs at fs. Keeping every D-th sample
    // without a filter folds everything above fs/2 back into the band (aliasing): a tone at f is heard at |f - k * fs|.
    // The alias filter (AA) prevents that, it is a 4th order Butterworth low-pass at 0.4 fs (two biquads, coefficients from
    // updateFilterCoefficients), calculated at the rate hw. Per sample and stage (transposed direct form II, b2 = b0):
    //
    //      y = b0 * x + z1;    z1 = b1 * x - a1 * y + z2;    z2 = b0 * x - a2 * y
    //
    // It runs on simulated input at every rate (it models the filter inside the codec, otherwise the ideal tone generator
    // would alias) and on real input only when D > 1 (the codec has its own filter at hw). With Aa (filter off) the frames
    // are simply dropped and the signal aliases. The user low-pass (FL) runs after the decimation and can not replace it.
    // The kept frames are packed to the start of chL / chR (the source index j * D is never below j, so this works in place).
    // A block that ends inside a group of D frames (after a read timeout) drops the incomplete group.
    // ==================================================================================================================
    if (aaActive) {
      for (int ch = 0; ch < 2; ch++) {
        float *x = (ch == 0) ? chL : chR;
        float (*z)[2] = aaState[ch];
        const float b0a = aa.b0[0], b1a = aa.b1[0], a1a = aa.a1[0], a2a = aa.a2[0];
        const float b0b = aa.b0[1], b1b = aa.b1[1], a1b = aa.a1[1], a2b = aa.a2[1];
        float z1a = z[0][0], z2a = z[0][1], z1b = z[1][0], z2b = z[1][1];
        for (int f = 0; f < hwFrames; f++) {
          const float in = x[f];
          const float ya = b0a * in + z1a;  z1a = b1a * in - a1a * ya + z2a;  z2a = b0a * in - a2a * ya;
          const float yb = b0b * ya + z1b;  z1b = b1b * ya - a1b * yb + z2b;  z2b = b0b * ya - a2b * yb;
          x[f] = yb;
        }
        z[0][0] = z1a; z[0][1] = z2a; z[1][0] = z1b; z[1][1] = z2b;
      }
    } else {
      memset(aaState, 0, sizeof(aaState));        // no stale memory when the filter is switched on again
    }
    if (D > 1) {
      for (int j = 1; j < frames; j++) { chL[j] = chL[j * D]; chR[j] = chR[j * D]; }
    }

    // ==================================================================================================================
    // SECTION 1d: QUANTIZER (Bq<1-16>, 16 = off). Reduces the resolution to B bits, after the decimation and before the
    // filters and gain, for microphones and simulated input alike. The 16 bit counts are rounded to a multiple of
    // step = 2^(16-B) (B = 16: step 1, off) and limited to the 16 bit range:
    //
    //      q = round(x / step) * step        (x / step is a multiplication by 1 / step, a power of 2, no division)
    //
    // Bq1 is a sign quantizer: +16384 for x >= 0, -16384 otherwise (keeps the zero crossings, loses the amplitude).
    // step, 1 / step and the limits are calculated once per block.
    // ==================================================================================================================
    if (cfg.q_bits < 16) {
      if (cfg.q_bits == 1) {
        for (int f = 0; f < frames; f++) {
          chL[f] = (chL[f] >= 0.0f) ? 16384.0f : -16384.0f;
          chR[f] = (chR[f] >= 0.0f) ? 16384.0f : -16384.0f;
        }
      } else {
        const float step = (float)(1 << (16 - cfg.q_bits)), invStep = 1.0f / step;
        for (int f = 0; f < frames; f++) {
          const float qL = roundToInt(chL[f] * invStep) * step, qR = roundToInt(chR[f] * invStep) * step;
          chL[f] = fminf(fmaxf(qL, -32768.0f), 32767.0f);
          chR[f] = fminf(fmaxf(qR, -32768.0f), 32767.0f);
        }
      }
    }

    // ==================================================================================================================
    // SECTION 2: FILTERS AND GAIN  (high-pass -> software gain -> low-pass, for the left and the right channel)
    // SECTION 3: SUBTRACTION       (result = right - Ng * left + Nb)
    //
    // The formulas and the meaning of the filters are explained at "AUDIO FILTERING" above. Each stage is a loop over the
    // block that runs only when the stage is on, both channels together (the two channels are independent, so the
    // processor can overlap their calculations). Each channel has its own filter memory; it is copied into local
    // variables before the loop and back after it. If the high-pass, the low-pass and the subtraction are off and the gain
    // is 1.0 (bypass), no stage runs and the samples are passed on unchanged.
    //
    // Section 3, the subtraction: the left microphone hears the background (room noise), the right microphone
    // hears the body sound plus the same background. Subtracting the filtered left signal, multiplied by a gain
    // that matches the two microphones (Ng), from the filtered right signal leaves mainly the body sound. Nb adds a
    // constant offset (in counts) to the result. Whatever reaches both microphones equally, like the radio bursts of
    // the Bluetooth, is removed as well.
    //
    // The results are rounded to whole numbers once: intL is the filtered left (background) channel, intR is the
    // filtered right channel, or the result of the subtraction if it is on. They are used for the data line and for
    // the DAC.
    // ==================================================================================================================
    if (bypass) {
      for (int f = 0; f < frames; f++) {
        intL[f] = buf[2 * f];
        intR[f] = buf[2 * f + 1];
      }
    } else {
      if (cfg.hp_en) {                            // stage 1: y[n] = a * ( y[n-1] + x[n] - x[n-1] )
        float xpL = leftFilterState.hpXPrev,  ypL = leftFilterState.hpYPrev;
        float xpR = rightFilterState.hpXPrev, ypR = rightFilterState.hpYPrev;
        for (int f = 0; f < frames; f++) {
          const float xL = chL[f], xR = chR[f];
          const float yL = hpA * (ypL + xL - xpL);
          const float yR = hpA * (ypR + xR - xpR);
          xpL = xL; ypL = yL;
          xpR = xR; ypR = yR;
          chL[f] = yL;
          chR[f] = yR;
        }
        leftFilterState.hpXPrev  = xpL; leftFilterState.hpYPrev  = ypL;
        rightFilterState.hpXPrev = xpR; rightFilterState.hpYPrev = ypR;
      }
      if (cfg.sw_gain != 1.0f) {                  // stage 2: software gain (a gain of exactly 1.0 changes nothing)
        const float g = cfg.sw_gain;
        for (int f = 0; f < frames; f++) {
          chL[f] *= g;
          chR[f] *= g;
        }
      }
      if (cfg.lp_en) {                            // stage 3: two low-pass stages, s += b * ( x - s )
        float a1L = leftFilterState.lp1State,  a2L = leftFilterState.lp2State;
        float a1R = rightFilterState.lp1State, a2R = rightFilterState.lp2State;
        for (int f = 0; f < frames; f++) {
          a1L += lpA * (chL[f] - a1L);
          a1R += lpA * (chR[f] - a1R);
          a2L += lpA * (a1L - a2L);
          a2R += lpA * (a1R - a2R);
          chL[f] = a2L;
          chR[f] = a2R;
        }
        leftFilterState.lp1State  = a1L; leftFilterState.lp2State  = a2L;
        rightFilterState.lp1State = a1R; rightFilterState.lp2State = a2R;
      }
      // Rounding: the left (background) channel is rounded before the subtraction changes the right one.
      if (cfg.nc_mode != 0) {                     // section 3: right = right - Ng * left + Nb
        const float ng = cfg.nc_gain, nb = cfg.nc_bias;
        for (int f = 0; f < frames; f++) {
          intL[f] = roundToInt(chL[f]);
          intR[f] = roundToInt(chR[f] - ng * chL[f] + nb);
        }
      } else {
        for (int f = 0; f < frames; f++) {
          intL[f] = roundToInt(chL[f]);
          intR[f] = roundToInt(chR[f]);
        }
      }
    }

    // ==================================================================================================================
    // SECTION 4: TELEMETRY
    // Merge the two frame schedules so a row due on both links is formatted once.
    // Each link can append the latest pressure reading to its own next due row.
    const auto layout = telemetryLayout(streams.mode, cfg.nc_mode);
    const uint8_t links = report && layout != PRESSURE_ROWS ? streams.links : 0;
    const uint16_t factors[] = {cfg.usb_decim, cfg.ble_decim};
    const auto pressure = streams.mode == APP_MODE_BOTH ? snapshotPressureTelemetry() : PressureTelemetry{};
    const uint32_t maxPressureAgeUs = max(1000000UL, 2 * P_RATE_INTERVAL_US(cfg.p_rate));
    const bool freshPressure = pressure.valid && micros() - pressure.sampleUs <= maxPressureAgeUs;
    size_t written[2] = {};
    int due[2];
    for (size_t link = 0; link < 2; ++link) {
      if (streams.generation[link] != audioStreamGeneration[link]) {
        audioStreamGeneration[link] = streams.generation[link];
        telemetryDecimators[link] = {};
        pressureSeen[link] = pressure.sequence;
      }
      const bool active = links & TELEMETRY_LINKS[link];
      due[link] = telemetryDecimators[link].firstDue(factors[link], active, frames);
      if (!active && pressure.valid) pressureSeen[link] = pressure.sequence;
    }
    const int valueCount = bothEars ? 1 : 2;
    for (int f = min(due[0], due[1]); f < frames; f = min(due[0], due[1])) {
      char row[24];
      char *p = row;
      for (int k = 0; k < valueCount; k++) {
        int32_t v;
        if (bothEars)    v = (intR[f] > 32767) ? 32767 : (intR[f] < -32768) ? -32768 : intR[f];   // as played
        else if (k == 0) v = intL[f];
        else             v = intR[f];
        uint32_t u = (v < 0) ? 0u - (uint32_t)v : (uint32_t)v;
        if (v < 0) *p++ = '-';
        char tmp[10];                                   // an unsigned 32 bit number has at most 10 digits
        int nd = 0;
        do {
          const uint32_t q = u / 10u;
          tmp[nd++] = (char)('0' + (u - q * 10u));      // last digit
          u = q;
        } while (u != 0u);
        while (nd > 0) *p++ = tmp[--nd];
        if (k + 1 < valueCount) *p++ = ',';
      }
      const size_t rowLength = p - row;
      for (size_t link = 0; link < 2; ++link) {
        if (due[link] != f) continue;
        due[link] += factors[link];
        auto &batch = telemetryBlocks[link];
        memcpy(batch + written[link], row, rowLength);
        written[link] += rowLength;
        if (freshPressure && pressureSeen[link] != pressure.sequence) {
          const size_t room = sizeof(batch) - written[link];
          const int length = snprintf(batch + written[link], room, ",%.1f", pressure.mmHg);
          if (length > 0 && (size_t)length < room - 1) written[link] += (size_t)length;
          pressureSeen[link] = pressure.sequence;
        }
        batch[written[link]++] = '\n';
      }
    }
    for (size_t link = 0; link < 2; ++link) {
      queueTelemetryBlock(link, telemetryBlocks[link], written[link], streams.generation[link], layout);
    }

    // ==================================================================================================================
    // SECTION 5: CLIP AND PLAY BACK
    // Filters, gain and subtraction can make a value larger than a 16 bit number can hold. Such values are
    // limited (clipped) to -32768 .. +32767, otherwise they would wrap around and sound like a loud crack. The
    // number of limited samples is shown by the i command.
    // What is played: subtraction off (N0): left and right as they are; N1: the result in both ears; N2: the left
    // (background) channel in the left ear and the result in the right ear. The source of the left ear is chosen once per
    // block (playL).
    // The samples replace the input samples in buf and are written to the codec DAC after the loops. In bypass the
    // input samples are already in buf.
    // The DAC runs at the codec rate hw: each processed frame is written D times (zero-order hold, D = 1 above 4 kHz).
    // The repeated samples make image tones that are audible, they show what reconstruction has to remove.
    // ==================================================================================================================
    if (!bypass) {
      const int32_t *playL = bothEars ? intR : intL;
      int32_t outL = holdL, outR = holdR;
      int o = 0;                                  // index in buf
      if (lhActive) {
        // Hold each kept playback frame until the next one. This phase and
        // the held samples carry across blocks independently of telemetry.
        const int decim = cfg.playback_decim;
        int nextKept = playbackFirst;
        for (int f = 0; f < frames; f++) {
          if (f == nextKept) {
            nextKept += decim;
            outL = playL[f];
            outR = intR[f];
            if      (outL >  32767) { outL =  32767; clippedOut = clippedOut + 1; }
            else if (outL < -32768) { outL = -32768; clippedOut = clippedOut + 1; }
            if      (outR >  32767) { outR =  32767; clippedOut = clippedOut + 1; }
            else if (outR < -32768) { outR = -32768; clippedOut = clippedOut + 1; }
          }
          for (int k = 0; k < D; k++) { buf[o++] = (int16_t)outL; buf[o++] = (int16_t)outR; }
        }
      } else {
        for (int f = 0; f < frames; f++) {
          outL = playL[f];
          outR = intR[f];
          if      (outL >  32767) { outL =  32767; clippedOut = clippedOut + 1; }
          else if (outL < -32768) { outL = -32768; clippedOut = clippedOut + 1; }
          if      (outR >  32767) { outR =  32767; clippedOut = clippedOut + 1; }
          else if (outR < -32768) { outR = -32768; clippedOut = clippedOut + 1; }
          for (int k = 0; k < D; k++) { buf[o++] = (int16_t)outL; buf[o++] = (int16_t)outR; }
        }
      }
      while (o < 2 * hwFrames) { buf[o++] = (int16_t)outL; buf[o++] = (int16_t)outR; }   // frames left after an incomplete group: hold the last value
      holdL = outL; holdR = outR;
    }
    if (peakL > audio_peak_l) audio_peak_l = peakL;
    if (peakR > audio_peak_r) audio_peak_r = peakR;
    audio_clip_in = audio_clip_in + clippedFrames;
    audio_clip_out = audio_clip_out + clippedOut;

    // ==================================================================================================================
    // SECTION 6: FADE (no clicks)
    // A sudden change of the signal, like switching the input, starting the audio or unmuting the codec, is heard as a
    // click. The main loop therefore asks for a fade (audio_fade_target = 0 or 1): the gain of the output moves
    // linearly to the target in AUDIO_FADE_MS, the main loop waits until the output is silent before it changes the
    // codec, and afterwards the output is held at zero for audio_settle_ms (the codec input needs some time to settle
    // after a start or a change of the input line) before it fades in. The data line is not sent during the hold, the
    // settling input would show up in it.
    // The three cases are chosen once per block: hold (silence), ramp (multiply by the changing gain, only while
    // fading), or nothing (gain 1, the samples stay as they are).
    // ==================================================================================================================
    if (settleLeft > 0) {
      memset(buf, 0, bytesRead);
      settleLeft -= sampleCount / 2;
      fadeGain = 0.0f;
    } else if (fadeGain != fadeTarget) {
      const float step = (fadeTarget > fadeGain) ? 1000.0f / (AUDIO_FADE_MS * hwHz) : -1000.0f / (AUDIO_FADE_MS * hwHz);
      for (int i = 0; i + 1 < sampleCount; i += 2) {
        fadeGain += step;
        if (step > 0.0f ? fadeGain > fadeTarget : fadeGain < fadeTarget) fadeGain = fadeTarget;
        buf[i]     = (int16_t)roundToInt(buf[i]     * fadeGain);
        buf[i + 1] = (int16_t)roundToInt(buf[i + 1] * fadeGain);
      }
    } else if (fadeGain == 0.0f) {
      memset(buf, 0, bytesRead);
    }
    audio_fade_level = fadeGain;
    const uint32_t procUs = micros() - t0;
    if (procUs > audio_proc_us_max) audio_proc_us_max = procUs;

    // Write the processed audio data back to the I2S interface.
    size_t txOffset = 0;
    while (txOffset < bytesRead) {
      size_t chunkWritten = 0;
      esp_err_t w = i2s_channel_write(i2s_tx, ((const uint8_t *)buf) + txOffset, bytesRead - txOffset, &chunkWritten, 100);
      if (w != ESP_OK || chunkWritten == 0) {
        lastAudioWriteError = w == ESP_OK ? ESP_ERR_INVALID_SIZE : w;
        ++audio_write_errors;
        break;
      }
      txOffset += chunkWritten;
    }
    if (carry != 0) memmove(buf, ((uint8_t *)buf) + bytesRead, carry);   // keep the incomplete frame for the next read
    audioFramesAccepted = audioFramesAccepted + frames;
    audio_blocks = audio_blocks + 1;
  }

  if (audio_running) {
    i2s_channel_disable(i2s_rx);
    i2s_channel_disable(i2s_tx);
  }
  audio_running = false;
  audio_task_handle = nullptr;
  vTaskDelete(nullptr);
}

// Waits until the audio task reports the requested state
bool waitAudioRunning(bool want, uint32_t timeoutMs) {
  const uint32_t t = millis();
  while (audio_running != want) {
    if (millis() - t > timeoutMs) return false;
    delay(1);
  }
  return true;
}

// Fades the output out and waits until it is silent (quiet = true), or holds it silent for settleMs and then fades it in
// (quiet = false). Used around everything that would click: start, stop, change of input or output. Does nothing if the
// audio is not running. The output is silent for the codec changes in between.
void audioQuiet(bool quiet, uint16_t settleMs) {
  if (!audio_running) return;
  if (quiet) {
    audio_fade_target = 0.0f;
    const uint32_t t = millis();
    while (audio_fade_level > 0.0f && millis() - t < 200) delay(1);
    delay(AUDIO_DMA_DEPTH_US(i2s_fs_khz * 1000.0f) / 1000 + 5);   // the faded audio has to leave the transmit buffers
  } else {
    audio_settle_ms = settleMs;
    audio_resettle = true;
    audio_fade_target = 1.0f;
  }
}

// Starts or stops the audio data flow (the codec stays configured). Stopping: fade out, mute, stop the I2S channels.
// Starting: the task starts silent, the codec is unmuted while the output is silent, then the output fades in after the
// settling time.
bool audioSetRunning(bool run) {
  if (!audioInitialized) return !run;
  if (run) {
    audio_fade_target = 0.0f;
    audio_run_req = true;
    if (!waitAudioRunning(true, 500)) {
      audio_run_req = false;
      LOGE("Audio task did not start");
      return false;
    }
    if (!codecWrite(CODEC_MUTE, 0)) {
      audio_run_req = false;
      return false;
    }
    audioQuiet(false, AUDIO_SETTLE_MS);
    return true;
  } else {
    audioQuiet(true, 0);
    const bool muted = codecWrite(CODEC_MUTE, 1);
    audio_run_req = false;
    const bool stopped = waitAudioRunning(false, 500);
    if (!stopped) LOGE("Audio task did not stop");
    return muted && stopped;
  }
}

bool ensureAudioReady() {
  if (audioInitialized) {
    if (!audio_task_exit) return true;
    if (!shutdownAudio()) return false;
  }

  oledMessage("Stethoscope", "Config codec...");
  if (!initES8388()) {
    oledMessage("Codec init", "FAILED");
    return false;
  }

  oledMessage("Stethoscope", "Config I2S...");
  if (!initI2SDriver()) {
    audioBoard.end();
    oledMessage("I2S init", "FAILED");
    return false;
  }

  // Stopped and muted until the run state says otherwise, the task owns the I2S channels from here on
  if (!codecWrite(CODEC_MUTE, 1)) {
    i2s_del_channel(i2s_tx);
    i2s_del_channel(i2s_rx);
    i2s_tx = i2s_rx = nullptr;
    audioBoard.end();
    return false;
  }
  audio_running   = false;
  audio_run_req   = false;
  audio_task_exit = false;
  if (xTaskCreatePinnedToCore(audioTask, "audio", AUDIO_TASK_STACK, nullptr, AUDIO_TASK_PRIORITY, &audio_task_handle, AUDIO_TASK_CORE) != pdPASS) {
    LOGE("Audio task creation failed");
    i2s_del_channel(i2s_tx);
    i2s_del_channel(i2s_rx);
    i2s_tx = i2s_rx = nullptr;
    audioBoard.end();
    oledMessage("Audio task", "FAILED");
    return false;
  }

  audioInitialized = true;
  codec_adc_sel = codec_dac_power = 0xFF;
  applied_in_src = applied_nc_mode = 0xFF;
  if (!applyRouting()) {
    shutdownAudio();
    return false;
  }
  LOGI("Audio subsystem ready");
  return true;
}

bool shutdownAudio() {
  if (!audioInitialized) return true;

  if (!audio_task_exit) {
    audioSetRunning(false);
    audio_task_exit = true;                        // the task deletes itself
  }
  for (int i = 0; i < 100 && audio_task_handle != nullptr; i++) delay(5);
  if (audio_task_handle != nullptr) {
    LOGE("Audio task did not exit");
    return false;                                  // the task can still own the driver
  }
  audio_task_exit = false;
  audio_running = false;
  const esp_err_t txResult = i2s_del_channel(i2s_tx);
  const esp_err_t rxResult = i2s_del_channel(i2s_rx);
  if (txResult != ESP_OK || rxResult != ESP_OK) {
    LOGE("i2s_del_channel failed");
  }
  i2s_tx = i2s_rx = nullptr;
  const bool codecStopped = audioBoard.end();
  audioInitialized = false;
  resetAudioFilterState();
  LOGI("Audio subsystem stopped");
  return txResult == ESP_OK && rxResult == ESP_OK && codecStopped;
}

// ===================== PRESSURE SENSOR ROUTINES =====================

// Measures the zero (cuff open to air, sensor still) and hands it to the driver. Blocks for about half a second,
// the audio task keeps running. PZERO_SAMPLES good readings are averaged and must be stable (scatter below
// PZERO_STD_MAX_MMHG) and close to the nominal zero (PZERO_BAND_DIV). Otherwise the previous zero is kept (the
// nominal zero if there was none) and false is returned. Called at the start of the pressure sensor and by Qz.
// The mean and the standard deviation are computed relative to the first reading to keep float precision.
bool measurePressureZero(Print &output) {
  pressureSampleValid = false;
  publishPressureTelemetry(0.0f, false, 0);
  mpr.stop();
  mpr.clear();
  mpr.start(PZERO_INTERVAL_US);

  float    s1 = 0.0f, s2 = 0.0f;
  uint32_t x0 = 0;
  uint16_t got = 0;
  const uint32_t t0 = millis();
  while (got < PZERO_SAMPLES && (millis() - t0) < 2000UL) {
    mpr.update();
    MprSample s;
    while (got < PZERO_SAMPLES && mpr.pop(s)) {
      if (got == 0) x0 = s.counts;
      const float d = (float)((int32_t)s.counts - (int32_t)x0);
      s1 += d;
      s2 += d * d;
      got++;
    }
    serviceOledFrame();
    delay(1);
  }

  // The driver goes back to what it was doing: stopped, or measuring at the normal rate with a fresh low-pass
  mpr.stop();
  mpr.clear();
  if (pressureRunning) mpr.start(P_RATE_INTERVAL_US(settings.p_rate));
  pressureFilterValid = false;

  if (got < (PZERO_SAMPLES * 4) / 5) {
    replyLine(output, LOG_LEVEL_WARN, "Pressure zero not changed: only %u of %u readings good (status 0x%02X)", (unsigned)got, (unsigned)PZERO_SAMPLES, (unsigned)mpr.status());
    return false;
  }
  const float mean = (float)x0 + s1 / (float)got;
  const float var  = (got > 1) ? (s2 - s1 * s1 / (float)got) / (float)(got - 1) : 0.0f;
  const float mmhgPerCount = mpr.toPressure(mpr.minCounts() + 1) - mpr.toPressure(mpr.minCounts());
  const float stdMmHg      = ((var > 0.0f) ? sqrtf(var) : 0.0f) * mmhgPerCount;
  const float offset       = mean - (float)mpr.minCounts();
  if (stdMmHg > PZERO_STD_MAX_MMHG) {
    replyLine(output, LOG_LEVEL_WARN, "Pressure zero not changed: readings scatter %.2f mmHg (limit %.1f), cuff moving or pressurized?", stdMmHg, PZERO_STD_MAX_MMHG);
    return false;
  }
  if (fabsf(offset) > (float)(mpr.maxCounts() - mpr.minCounts()) / PZERO_BAND_DIV) {
    replyLine(output, LOG_LEVEL_WARN, "Pressure zero not changed: mean %.0f counts is %+.0f from the nominal zero (%+.1f mmHg), cuff open to air?", mean, offset, offset * mmhgPerCount);
    return false;
  }
  mpr.setZero(mean);
  pressureZeroOk = true;
  replyLine(output, LOG_LEVEL_INFO, "Pressure zero = %.0f counts (%+.2f mmHg from nominal), scatter %.2f mmHg", mean, offset * mmhgPerCount, stdMmHg);
  return true;
}

uint32_t i2cClockHz(const Settings &s) {
  return s.fast_i2c ? I2C_FAST_HZ : I2C_DEFAULT_HZ;
}

bool startSharedI2c(uint32_t clockHz) {
  sharedI2cOnline = Wire.begin(MY_I2C_SDA, MY_I2C_SCL, clockHz);
  if (sharedI2cOnline) Wire.setTimeOut(MY_I2CCLOCKSTRETCH);
  return sharedI2cOnline;
}

bool setSharedI2cClock(uint32_t clockHz) {
  if (!sharedI2cOnline) return false;
  const uint32_t previousClock = Wire.getClock();
  if (previousClock == clockHz) return true;
  if (Wire.setClock(clockHz) && Wire.getClock() == clockHz) return true;
  if (previousClock != 0 && Wire.getClock() != previousClock) {
    if (!Wire.setClock(previousClock) || Wire.getClock() != previousClock) {
      LOGE("Could not restore the previous I2C clock. Send Lir to restart the bus.");
    }
  }
  return false;
}

bool restartSharedI2c(bool automatic) {
  const bool previousFailure = i2cRecovery.attempts != 0 && !i2cRecovery.reopened;
  ++i2cRecovery.attempts;
  i2cRecovery.automatic = automatic;
  i2cRecovery.pressure = i2cRecovery.codec = i2cRecovery.gauge = i2cRecovery.oled = "unchecked";
  const bool released = !sharedI2cOnline || Wire.end();
  i2cRecovery.linesSampled = released;
  if (released) {
    sharedI2cOnline = false;
    pinMode(MY_I2C_SDA, INPUT_PULLUP);
    pinMode(MY_I2C_SCL, INPUT_PULLUP);
    delayMicroseconds(100);
    i2cRecovery.sdaHigh = digitalRead(MY_I2C_SDA) == HIGH;
    i2cRecovery.sclHigh = digitalRead(MY_I2C_SCL) == HIGH;
  }
  i2cRecovery.reopened = released && startSharedI2c(i2cClockHz(settings));
  sharedI2cCheckPending = i2cRecovery.reopened;
  pressureSampleValid = pressureFilterValid = false;
  publishPressureTelemetry(0.0f, false, 0);
  updateOLED = true;
  if (i2cRecovery.reopened) {
    if (oledReady && oledFrameOffset < OLED_FRAME_BYTES) queueOledFrame();
  } else {
    ++i2cRecovery.controllerFailures;
    if (automatic && !previousFailure) LOGE("MPRLS shared I2C restart failed. Send i for status.");
    if (sharedI2cOnline) Wire.setTimeOut(MY_I2CCLOCKSTRETCH);
    if (oledReady) recordOledFailure("I2C restart", -1);
    if (batteryGaugeInitialized) recordBatteryFailure("I2C restart", MAX17043_VERSION, -1);
    batteryGaugeInitialized = batteryGaugeSettling = false;
    batteryGaugeAttemptMs = millis();
    invalidateBatterySample();
  }
  return i2cRecovery.reopened;
}

bool ensurePressureReady() {
  if (pressureInitialized) return true;

  oledMessage("Pressure mode", "Initializing...");

  // The driver retries, resets the sensor (RST pin) and counts everything itself. It asks us for the things it can not
  // do: restart the I2C bus (shared with the codec, display and battery gauge; only the main loop uses it, so there is
  // no bus lock) and tell the user when it gave up (it keeps trying every second).
  static const MprCallbacks recovery = {
    [](void *) { LOGW("MPR: resetting the sensor"); },
    [](void *, bool ok) { if (!ok) LOGW("MPR: sensor did not come back after the reset"); },
    [](void *) { return restartSharedI2c(true); },
    [](void *) { LOGE("MPR: sensor does not answer, trying again every second"); oledMessage("Pressure error", "No sensor answer"); },
    nullptr
  };
  mpr.setRecoveryCallbacks(recovery);

  if (!mpr.begin(Wire)) {
    char msg[96];
    MPR::statusString(mpr.status(), msg, sizeof(msg));
    LOGE("MPR init failed: %s, I2C: %s", msg, MPR::i2cResultString(mpr.lastI2CResult()));
    oledMessage("Pressure init", "FAILED");
    return false;
  }
  mpr.setCal(1.0f / settings.p_cal);               // mmHg = (reading - zero) / p_cal, the driver multiplies

  oledMessage("Zeroing...", "Open cuff to air");
  holdOledMessage(500);
  pressureZeroOk = false;
  if (!measurePressureZero(firmwareDiagnostics)) {                    // measurements still work, with the nominal zero
    oledMessage("Zero not verified", "Open cuff, send Qz");
    holdOledMessage(1500);
  }
  pressureInitialized = true;

  LOGI("Pressure subsystem ready");
  return true;
}

// ===================== SLEEPING & WAKING =====================

void requestDeepSleep(const char *reason, bool manual = false, bool lowBattery = false) {
  if (replyAction != ReplyAction::None) return;
  if (!manual && sleepRetryDeferred && millis() - sleepRejectedMs < SLEEP_RETRY_MS) return;
  sleepRestoreBle = ble_on;
  sleepForLowBattery = lowBattery;
  scheduleReplyAction(ReplyAction::Sleep, CommandSource::Usb);
  LOGI("%s, preparing for deep sleep", reason);
  oledMessage("Sleeping...", reason, "Press to wake", false);
}

void cancelDeepSleep(const char *reason) {
  LOGW("Sleep canceled: %s", reason);
  sleepRetryDeferred = true;
  sleepRejectedMs = millis();
  if (sleepRestoreBle && !ble_on && !bleShutdownIncomplete) bleStart();
  updateOLED = true;
  replyAction = ReplyAction::None;
}

void stopAcquisitionForShutdown() {
  mpr.stop();
  pressureRunning = false;
  pressureSampleValid = false;
  publishPressureTelemetry(0.0f, false, 0);
  shutdownAudio();
}

void releaseSleepPinPair(int first, int second) {
  for (int pin : {first, second}) {
    const auto gpio = static_cast<gpio_num_t>(pin);
    if (!rtc_gpio_is_valid_gpio(gpio)) continue;
    const esp_err_t holdResult = rtc_gpio_hold_dis(gpio);
    const esp_err_t muxResult = rtc_gpio_deinit(gpio);
    if (holdResult != ESP_OK || muxResult != ESP_OK) LOGE("Could not release sleep GPIO %d", pin);
  }
}

bool isolateSleepPinPair(int first, int second) {
  const auto firstGpio = static_cast<gpio_num_t>(first);
  const auto secondGpio = static_cast<gpio_num_t>(second);
  if (!rtc_gpio_is_valid_gpio(firstGpio) || !rtc_gpio_is_valid_gpio(secondGpio)) return false;
  if (rtc_gpio_isolate(firstGpio) == ESP_OK && rtc_gpio_isolate(secondGpio) == ESP_OK) return true;
  releaseSleepPinPair(first, second);
  LOGW("Could not isolate sleep GPIOs %d and %d", first, second);
  return false;
}

bool isolateSharedI2cSleepPins() {
  const auto sda = static_cast<gpio_num_t>(MY_I2C_SDA);
  const auto scl = static_cast<gpio_num_t>(MY_I2C_SCL);
  if (!rtc_gpio_is_valid_gpio(sda) || !rtc_gpio_is_valid_gpio(scl)) return false;
  if (sharedI2cOnline && !Wire.end()) {
    LOGW("Could not stop I2C for sleep pin isolation");
    return false;
  }
  sharedI2cOnline = false;
  return isolateSleepPinPair(MY_I2C_SDA, MY_I2C_SCL);
}

#if defined(PIN_I2C_POWER) || defined(NEOPIXEL_POWER)
void holdPowerOffForSleep(gpio_num_t pin) {
  if (rtc_gpio_init(pin) != ESP_OK || rtc_gpio_set_level(pin, 0) != ESP_OK ||
      rtc_gpio_set_direction(pin, RTC_GPIO_MODE_OUTPUT_ONLY) != ESP_OK ||
      rtc_gpio_hold_en(pin) != ESP_OK) {
    LOGW("Could not hold power enable GPIO %d off for sleep", static_cast<int>(pin));
  }
}

void restorePowerEnable(gpio_num_t pin) {
  // Preload the digital output before releasing the RTC pad hold.
  gpio_set_level(pin, 1);
  const esp_err_t holdResult = rtc_gpio_hold_dis(pin);
  const esp_err_t muxResult = rtc_gpio_deinit(pin);
  if (holdResult != ESP_OK || muxResult != ESP_OK) {
    LOGE("Could not release power enable GPIO %d", static_cast<int>(pin));
  }
  pinMode(pin, OUTPUT);
  digitalWrite(pin, HIGH);
}
#endif

#ifdef PIN_I2C_POWER
void restoreStemmaPower() {
  restorePowerEnable(static_cast<gpio_num_t>(PIN_I2C_POWER));
  delay(20);  // Allow the STEMMA QT rail and its devices to settle before I2C starts.
}
#endif

void finishDeepSleep() {
  if (sleepForLowBattery && externalPowerPresent()) {
    if (batteryStartupBlocked) ESP.restart();
    cancelDeepSleep("external power detected");
    return;
  }
  if (!sleepForLowBattery && digitalRead(MY_BUTTON) == LOW) {
    cancelDeepSleep("wake button held");
    return;
  }
  stopAcquisitionForShutdown();
  if (sleepForLowBattery) {
    lowBatteryWakeLock = true;
    batteryStartupBlocked = true;
  }
  const bool gaugeWasReady = batteryGaugeInitialized;
  if (gaugeWasReady) setGaugeSleep(true);
  invalidateBatterySample();
  oledSleepResult = OledSleepResult::Unavailable;
  oledSleepError = 0;
  if (oledReady) {
    if (writeOledPower(false)) {
      oledSleepResult = OledSleepResult::Acknowledged;
    } else {
      oledSleepResult = OledSleepResult::Failed;
      oledSleepError = lastOledError;
    }
  }
  captureCodecSleepRegisters();
  // During low-battery shutdown a held button can wake only on release.
  const int wakeLevel = sleepForLowBattery && digitalRead(MY_BUTTON) == LOW ? HIGH : LOW;
  const bool armed = rtc_gpio_init(MY_BUTTON) == ESP_OK &&
                     rtc_gpio_set_direction(MY_BUTTON, RTC_GPIO_MODE_INPUT_ONLY) == ESP_OK &&
                     rtc_gpio_pullup_en(MY_BUTTON) == ESP_OK &&
                     rtc_gpio_pulldown_dis(MY_BUTTON) == ESP_OK &&
                     esp_sleep_enable_ext0_wakeup(MY_BUTTON, wakeLevel) == ESP_OK;
  firmwareDiagnostics.drain();
  drainUsb();
  bool stemmaPowerInterrupted = false;
  if (armed && rtc_gpio_get_level(MY_BUTTON) != wakeLevel) {
    const bool busWasOnline = sharedI2cOnline;
    sleepI2cPinsIsolated = isolateSharedI2cSleepPins();
    // The board pulls EOC low and keeps the active-low reset deasserted.
    sleepPressurePinsIsolated = isolateSleepPinPair(MY_MPRLS_EOC, MY_MPRLS_RST);
#ifdef PIN_I2C_POWER
    if (sleepI2cPinsIsolated) {
      holdPowerOffForSleep(static_cast<gpio_num_t>(PIN_I2C_POWER));
      stemmaPowerInterrupted = true;
    }
#endif
#ifdef NEOPIXEL_POWER
    holdPowerOffForSleep(static_cast<gpio_num_t>(NEOPIXEL_POWER));
#endif
    firmwareDiagnostics.drain();
    drainUsb();
    if (rtc_gpio_get_level(MY_BUTTON) != wakeLevel) esp_deep_sleep_try_to_start();

#ifdef NEOPIXEL_POWER
    restorePowerEnable(static_cast<gpio_num_t>(NEOPIXEL_POWER));
#endif
#ifdef PIN_I2C_POWER
    if (stemmaPowerInterrupted) restoreStemmaPower();
#endif
    if (sleepI2cPinsIsolated) releaseSleepPinPair(MY_I2C_SDA, MY_I2C_SCL);
    if (sleepPressurePinsIsolated) releaseSleepPinPair(MY_MPRLS_EOC, MY_MPRLS_RST);
    sleepI2cPinsIsolated = false;
    sleepPressurePinsIsolated = false;
    if (busWasOnline && !sharedI2cOnline && !startSharedI2c(i2cClockHz(settings))) {
      LOGE("Could not restart I2C after canceled sleep");
    }
    if (stemmaPowerInterrupted) oledReady = false;
  }

  // Returning means the wake pin was asserted, could not be armed, or sleep was rejected.
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
  rtc_gpio_deinit(MY_BUTTON);
  pinMode(MY_BUTTON, INPUT_PULLUP);
  if (gaugeWasReady) initBatteryGauge();
  if (!sleepForLowBattery) {
    if (stemmaPowerInterrupted) {
      oledReady = sharedI2cOnline && initOLED();
    } else if (oledReady && oledEnabled && writeOledPower(true)) {
      displayContent = 0;
    }
    setAppMode(settings.mode);
  } else {
    sleepRestoreBle = false;
  }
  cancelDeepSleep(armed ? "wake input active or deep sleep rejected" : "could not arm wake pin");
}

// Debounced button: a short press switches the screen (status, battery), holding it for BUTTON_LONG_PRESS_US shows
// "Release button" and releasing it goes to deep sleep.
void serviceButton(uint32_t nowUs) {
  const int reading = digitalRead(MY_BUTTON);
  if (reading != button_raw_state) { button_raw_state = reading; last_button_change_us = nowUs; }
  if (button_raw_state != button_state && (nowUs - last_button_change_us) >= BUTTON_DEBOUNCE_US) {
    button_state = button_raw_state;
    if (button_state == LOW) {
      button_pressed_us = nowUs;
      button_long_shown = false;
    } else if (button_ignore_release) {
      button_ignore_release = false;
    } else if (nowUs - button_pressed_us >= BUTTON_LONG_PRESS_US) {
      requestDeepSleep("Button", true);
    } else {
      screenMode = (screenMode == SCREEN_STATUS) ? SCREEN_BATTERY : SCREEN_STATUS;
      updateOLED = true;
      lastOledMs = 0;
    }
  }
  if (button_state == LOW && !button_ignore_release && !button_long_shown && (nowUs - button_pressed_us) >= BUTTON_LONG_PRESS_US) {
    oledMessage("Release button", "to go to sleep", "", false);
    button_long_shown = true;
  }
}

void printWakeReason() {
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  const char *reason = (cause == ESP_SLEEP_WAKEUP_EXT0) ? "EXT0 (button)" : "power-on/reset/other";
  LOGI("Wake reason: %s", reason);
}

// ===================== PRINTING =====================

void applyLogLevel(int level) {
  logSetLevel(level);
}

void printCodecVolumeStatus(Print &output, int level, const Settings &s) {
  int inIdx, inDb, inFactor;
  getInputGainInfo(s.in_vol, inIdx, inDb, inFactor);

  int outReg;
  float outDb, outFactor;
  getOutputGainInfo(s.out_vol, outReg, outDb, outFactor);

  replyLine(output, level, "  HW input gain    : idx %d = %+d dB, x%d (Gi, setting %d)", inIdx, inDb, inFactor, s.in_vol);
  replyLine(output, level, "  HW output gain   : setting %d = reg %d, %+.1f dB, x%.3f (Go)", s.out_vol, outReg, outDb, outFactor);
}

void printSettings(Print &output, int level, const Settings &s) {
  replyLine(output, level, "  Mode at boot     : %s (m)", modeName(s.mode));
  replyLine(output, level, "  Autostart        : %s (A)", s.autostart ? "ON" : "OFF");
  replyLine(output, level, "  Input source     : %s (a)", s.in_src == IN_SRC_LINE1 ? "Line 1" : s.in_src == IN_SRC_LINE2 ? "Line 2" :
                                       s.in_src == IN_SRC_TONES ? "simulated tones" : "simulated tones + noise");
  replyLine(output, level, "  Output line      : Line %u (o)", s.out_line);
  replyLine(output, level, "  Simulation       : left %.1f Hz amp %u, right %.1f Hz amp %u, noise amp %u (Tl, Tr, Tn)", s.tone_l_hz, s.tone_l_amp, s.tone_r_hz, s.tone_r_amp, s.noise_amp);
  if (s.tone_l_hz > SIM_TONE_ALIAS_HZ(s.fs_khz * 1000.0f) || s.tone_r_hz > SIM_TONE_ALIAS_HZ(s.fs_khz * 1000.0f))
    replyLine(output, level, "  Warning          : a tone is above 0.45 x the sample rate (%.0f Hz), it will alias (Aa) or be removed (AA)", SIM_TONE_ALIAS_HZ(s.fs_khz * 1000.0f));
  replyLine(output, level, "  Data links       : USB %s, BLE %s (z)", (s.data_out & DATA_OUT_USB) ? "on" : "off", (s.data_out & DATA_OUT_BLE) ? "on" : "off");
  printCodecVolumeStatus(output, level, s);
  if (s.q_bits == 16) replyLine(output, level, "  Quantizer        : OFF, 16 bit (Bq)");
  else                replyLine(output, level, "  Quantizer        : %u bit, step %u counts, %u levels (Bq)", s.q_bits, 1U << (16 - s.q_bits), 1U << s.q_bits);
  replyLine(output, level, "  Software gain    : %.2f (Gs)", s.sw_gain);
  replyLine(output, level, "  High-pass filter : %s @ %.1f Hz (FH/Fh)", s.hp_en ? "ON " : "OFF", s.hp_fc);
  replyLine(output, level, "  Low-pass filter  : %s @ %.1f Hz (FL/Fl)", s.lp_en ? "ON " : "OFF", s.lp_fc);
  replyLine(output, level, "  Subtraction R-L  : %s, left gain %.2f, bias %.0f (N, Ng, Nb)",
        s.nc_mode == 0 ? "OFF" : s.nc_mode == 1 ? "ON, result in both ears" : "ON, left original and right result", s.nc_gain, s.nc_bias);
  replyLine(output, level, "  Pressure rate    : %u readings per second (Qr), output every %u-th reading = %.2f values per second (Lp)", s.p_rate, s.p_decim, (float)s.p_rate / s.p_decim);
  replyLine(output, level, "  Pressure         : low-pass %s @ %.1f Hz (QF, Qf), range 0.1 to %.1f Hz, calibration factor %.4f (Qc)",
        s.p_lp_en ? "ON " : "OFF", s.p_lp_fc, P_LP_FC_MAX(s.p_rate), s.p_cal);
  if (s.p_rate < P_RATE_REC_MIN || s.p_rate > P_RATE_REC_MAX)
    replyLine(output, level, "  Warning          : pressure rate is outside the recommended %d to %d per second (Qr)", P_RATE_REC_MIN, P_RATE_REC_MAX);
  if (s.p_lp_en && s.p_lp_fc > P_LP_FC_MAX(s.p_rate))
    replyLine(output, level, "  Warning          : pressure low-pass %.1f Hz is above 0.4 x the reading rate (%.1f Hz), it does not filter (Qf or Qr)", s.p_lp_fc, P_LP_FC_MAX(s.p_rate));
  replyLine(output, level, "  Sample rate      : %u kHz (R), codec runs at %u kHz, keeps every %u-th frame", s.fs_khz, HW_KHZ(s.fs_khz), HW_KHZ(s.fs_khz) / s.fs_khz);
  replyLine(output, level, "  Alias filter     : %s (AA/Aa), 4th order low-pass at 0.4 x %u kHz", s.aa_en ? "ON " : "OFF", s.fs_khz);
  if (!s.aa_en && s.in_src < IN_SRC_TONES && s.fs_khz >= 8)
    replyLine(output, level, "  Warning          : the codec alias filter stays active at 8 kHz and higher. Use LH playback decimation or R1, R2, R4 to demonstrate aliasing.");
  replyLine(output, level, "  Telemetry        : Lsa%u USB, Lba%u BLE, payload estimates Lsu%lu Lbu%lu bytes/s",
        s.usb_decim, s.ble_decim, (unsigned long)s.usb_payload_bps, (unsigned long)s.ble_payload_bps);
  if (s.aud_dec) replyLine(output, level, "  Audio playback   : LH%u, sample and hold at %.0f Hz", s.playback_decim, s.fs_khz * 1000.0f / s.playback_decim);
  else replyLine(output, level, "  Audio playback   : Lh, full rate (stored hold factor %u)", s.playback_decim);
  const uint16_t largestFactor = max(s.usb_decim, s.ble_decim);
  if (largestFactor > 1 && (!s.lp_en || s.lp_fc > 0.5f * s.fs_khz * 1000.0f / largestFactor))
    replyLine(output, level, "  Warning          : the link with factor %u may alias at the current low-pass setting", largestFactor);
  replyLine(output, level, "  Log level        : %u (l)", s.log_level);
  replyLine(output, level, "  OLED contrast    : Oc%u", s.oled_contrast);
  replyLine(output, level, "  I2C clock        : %lu kHz (%s)", (unsigned long)(i2cClockHz(s) / 1000), s.fast_i2c ? "LI" : "Li");
  char powerCommand[24] = "Lbpd (mode default)";
  if (s.ble_pwr != BLE_PWR_AUTO) snprintf(powerCommand, sizeof(powerCommand), "Lbp%d dBm", s.ble_pwr);
  replyLine(output, level, "  BLE              : %s at boot, name Lbn%s, mode Lbm%u (%s), power %s", s.ble_en ? "ON" : "OFF", s.ble_name, s.ble_mode, bleModeName(s.ble_mode), powerCommand);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  replyLine(output, level, "  Serial baud rate : %lu (Ls, no effect: native USB has no baud rate)", (unsigned long)s.serial_baud);
#else
  replyLine(output, level, "  Serial baud rate : %lu (Ls, used after reboot)", (unsigned long)s.serial_baud);
#endif
  replyLine(output, level, "Configuration commands:");
  replyLine(output, level, "m%u", s.mode);
  replyLine(output, level, "A%u", s.autostart ? 1u : 0u);
  replyLine(output, level, "R%u", s.fs_khz);
  replyLine(output, level, "%s", s.aa_en ? "AA" : "Aa");
  replyLine(output, level, "a%u", s.in_src);
  replyLine(output, level, "o%u", s.out_line);
  replyLine(output, level, "Gi%d", inputGainIndex(s.in_vol));
  replyLine(output, level, "Go%d", s.out_vol);
  replyLine(output, level, "Gs%.9g", s.sw_gain);
  replyLine(output, level, "Bq%u", s.q_bits);
  replyLine(output, level, "Fh");
  replyLine(output, level, "Fl");
  replyLine(output, level, "%s%.9g", s.hp_en ? "FH" : "Fh", s.hp_fc);
  replyLine(output, level, "%s%.9g", s.lp_en ? "FL" : "Fl", s.lp_fc);
  replyLine(output, level, "N%u", s.nc_mode);
  replyLine(output, level, "Ng%.9g", s.nc_gain);
  replyLine(output, level, "Nb%.9g", s.nc_bias);
  replyLine(output, level, "Tl%.9g,%u", s.tone_l_hz, s.tone_l_amp);
  replyLine(output, level, "Tr%.9g,%u", s.tone_r_hz, s.tone_r_amp);
  replyLine(output, level, "Tn%u", s.noise_amp);
  replyLine(output, level, "Qr%u", s.p_rate);
  replyLine(output, level, "Qf");
  replyLine(output, level, "%s%.9g", s.p_lp_en ? "QF" : "Qf", s.p_lp_fc);
  replyLine(output, level, "Qc%.9g", s.p_cal);
  replyLine(output, level, "Lp%u", s.p_decim);
  replyLine(output, level, "LH%u", s.playback_decim);
  if (!s.aud_dec) replyLine(output, level, "Lh");
  replyLine(output, level, "Lsa%u", s.usb_decim);
  replyLine(output, level, "Lba%u", s.ble_decim);
  replyLine(output, level, "Lsu%lu", (unsigned long)s.usb_payload_bps);
  replyLine(output, level, "Lbu%lu", (unsigned long)s.ble_payload_bps);
  replyLine(output, level, "Oc%u", s.oled_contrast);
  replyLine(output, level, "%s", s.fast_i2c ? "LI" : "Li");
  replyLine(output, level, "Ls%lu", (unsigned long)s.serial_baud);
  replyLine(output, level, "Lbn%s", s.ble_name);
  replyLine(output, level, "Lbm%u", s.ble_mode);
  if (s.ble_pwr == BLE_PWR_AUTO) replyLine(output, level, "Lbpd");
  else replyLine(output, level, "Lbp%d", s.ble_pwr);
  replyLine(output, level, "%s", s.ble_en ? "LB" : "Lb");
  replyLine(output, level, "l%u", s.log_level);
}

void printAllSettings(Print &output) {
  replyLine(output, REPLY_QUERY, "Current settings:");
  replyLine(output, REPLY_QUERY, "Active mode: %s | Measurement: %s | Audio: %s | Pressure: %s | Data output: %s", modeName(appMode),
        measurement_running ? "RUNNING" : "STOPPED", audioInitialized ? "ready" : "off", pressureInitialized ? "ready" : "off", data_reporting ? "ON" : "OFF");
  if (batteryDisplayFresh()) replyLine(output, REPLY_QUERY, "Battery: %.0f %%", batteryPercent);
  printSettings(output, REPLY_QUERY, settings);
}

void printSystemInfo(Print &output) {
  const int64_t nowUs = esp_timer_get_time();
  static int64_t previousStatusUs = 0;
  static uint32_t previousFrames = 0, previousPressure = 0, previousPasses = 0;
  const uint32_t frames = audioFramesAccepted;
  const uint32_t pressures = pressureAccepted;
  const uint32_t passes = foregroundPasses;
  const float statusSeconds = (nowUs - previousStatusUs) * 1.0e-6f;
  replyLine(output, REPLY_QUERY, "Stethoscope & BP Brick v%s, %s, uptime %lu s, free heap %lu bytes",
        STR(APP_VERSION), ESP.getChipModel(), millis() / 1000UL, (unsigned long)ESP.getFreeHeap());
  constexpr uint32_t heapCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  replyLine(output, REPLY_QUERY, "Internal 8-bit heap: free %u, boot minimum %u, largest block %u bytes",
        (unsigned)heap_caps_get_free_size(heapCaps), (unsigned)heap_caps_get_minimum_free_size(heapCaps),
        (unsigned)heap_caps_get_largest_free_block(heapCaps));
  if (previousStatusUs && statusSeconds > 0.0f) {
    replyLine(output, REPLY_QUERY, "Since previous i (%.2f s): %.1f loop passes/s, %.1f processed audio frames/s, %.1f accepted pressure samples/s",
        statusSeconds, (passes - previousPasses) / statusSeconds, (frames - previousFrames) / statusSeconds,
        (pressures - previousPressure) / statusSeconds);
  }
#if !CONFIG_FREERTOS_SMP && configGENERATE_RUN_TIME_STATS && INCLUDE_xTaskGetIdleTaskHandle && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER
  static configRUN_TIME_COUNTER_TYPE previousIdle[configNUMBER_OF_CORES]{};
  for (BaseType_t core = 0; core < configNUMBER_OF_CORES; ++core) {
    const auto idle = ulTaskGetIdleRunTimeCounterForCore(core);
    if (previousStatusUs && statusSeconds > 0.0f) {
      const float idleFraction = (idle - previousIdle[core]) * 1.0e-6f / statusSeconds;
      replyLine(output, REPLY_QUERY, "CPU core %d: %.1f%% busy since previous i", (int)core,
                100.0f * (1.0f - std::min(1.0f, idleFraction)));
    }
    previousIdle[core] = idle;
  }
#endif
  previousStatusUs = nowUs;
  previousFrames = frames;
  previousPressure = pressures;
  previousPasses = passes;
  replyLine(output, REPLY_QUERY, "Boot: %s profile | reset code: %d | wake: %s",
            bootLoadedProfile ? "saved" : "factory",
            static_cast<int>(esp_reset_reason()),
            esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0 ? "button" : "power-on/reset/other");
  replyLine(output, REPLY_QUERY, "  Audio %s | pressure %s | gauge %s | OLED %s | BLE %s",
            bootAudioReady ? "ready" : "inactive/unavailable", bootPressureReady ? "ready" : "inactive/unavailable",
            bootGaugeReady ? "ready" : "unavailable", bootOledDetected ? "detected" : "unavailable",
            bootBleReady ? "started" : "off/unavailable");
  replyLine(output, REPLY_QUERY, "Current: m%u %s | acquisition %s | A%u", settings.mode, modeName(appMode),
            measurement_running ? "running" : "stopped", settings.autostart ? 1u : 0u);
  if (lastSettingsFailure) replyLine(output, REPLY_QUERY, "Last rejected settings operation: %s. %s", lastSettingsFailure,
                                    lastSettingsRollbackIncomplete ? "Audio recovery incomplete" : "Previous configuration kept");
  const struct { const char *name; const ProfileDeviceResult &result; } profileDevices[] = {
    {"I2C", profileClock}, {"MPRLS", profilePressure}, {"ES8388/I2S", profileAudio},
    {"OLED", profileOled}, {"BLE", profileRadio},
  };
  for (const auto &device : profileDevices) {
    if (device.result.failure) replyLine(output, REPLY_QUERY, "Profile %s: %s (%s failed)",
        device.name, device.result.recovered ? "using factory defaults" : "unavailable",
        device.result.failure);
  }
  const float fsNow = settings.fs_khz * 1000.0f;

  replyLine(output, REPLY_QUERY, "Audio");
  replyLine(output, REPLY_QUERY, " Audio clock       : sample rate setting %u kHz, I2S clock running at %u kHz (codec rate, at least 8 kHz)", settings.fs_khz, i2s_fs_khz);
  replyLine(output, REPLY_QUERY, " Audio task        : %s, %lu blocks, read/write errors %lu/%lu",
        audio_running ? "running" : "idle", (unsigned long)audio_blocks, (unsigned long)audio_read_errors, (unsigned long)audio_write_errors);
  if (codecSleepRegisters.captured) {
    char values[CODEC_POWER_REG_COUNT][7];
    for (size_t i = 0; i < CODEC_POWER_REG_COUNT; ++i) {
      if (codecSleepRegisters.readMask & (1U << i)) {
        snprintf(values[i], sizeof(values[i]), "0x%02X", static_cast<unsigned>(codecSleepRegisters.values[i]));
      } else {
        strcpy(values[i], "unread");
      }
    }
    replyLine(output, REPLY_QUERY, " ES8388 pre-sleep  : 0x01=%s 0x02=%s 0x03=%s 0x04=%s 0x05=%s 0x06=%s",
        values[0], values[1], values[2], values[3], values[4], values[5]);
  }
  replyLine(output, REPLY_QUERY, " I2S last read/write errors: %s / %s; DMA overflow count unavailable",
        esp_err_to_name(lastAudioReadError), esp_err_to_name(lastAudioWriteError));
  replyLine(output, REPLY_QUERY, "                     block time: processing max %lu us, max gap between blocks %lu us (DMA holds %d us)",
        (unsigned long)audio_proc_us_max, (unsigned long)audio_gap_us_max,
        (int)AUDIO_DMA_DEPTH_US(HW_KHZ(settings.fs_khz) * 1000.0f));
  replyLine(output, REPLY_QUERY, " Input level       : left peak %ld (%.0f %% of full scale), right peak %ld (%.0f %%), %lu frames at full scale since the last i",
        (long)audio_peak_l, 100.0f * audio_peak_l / 32768.0f, (long)audio_peak_r, 100.0f * audio_peak_r / 32768.0f, (unsigned long)audio_clip_in);
  // Input noise and effective bits since the last i: sigma = sqrt(sum x^2 / n - mean^2), ENOB = log2(65536 / (sigma * sqrt(12))).
  // With a quiet input (nothing near the microphone, or Line 2 with the jack open) this is the noise floor of the whole input
  // chain (microphone, amplifier, codec), so ENOB is an upper limit of what the system resolves.
  uint32_t nN; int64_t nSum[2], nSq[2];
  portENTER_CRITICAL(&noise_mux);
  nN = noise_n; nSum[0] = noise_sum[0]; nSum[1] = noise_sum[1]; nSq[0] = noise_sumsq[0]; nSq[1] = noise_sumsq[1];
  noise_n = 0; noise_sum[0] = noise_sum[1] = 0; noise_sumsq[0] = noise_sumsq[1] = 0;
  portEXIT_CRITICAL(&noise_mux);
  if (settings.in_src >= IN_SRC_TONES)       replyLine(output, REPLY_QUERY, " Input noise       : n/a (simulated input)");
  else if (nN < 1000)                        replyLine(output, REPLY_QUERY, " Input noise       : n/a (%lu samples since the last i, at least 1000 needed; is the audio running?)", (unsigned long)nN);
  else if (audio_clip_in > 0)                replyLine(output, REPLY_QUERY, " Input noise       : n/a (the input was clipped in this interval)");
  else {
    for (int ch = 0; ch < 2; ch++) {
      const double mean = (double)nSum[ch] / nN;
      const double var = (double)nSq[ch] / nN - mean * mean;
      const double sigma = var > 0.0 ? sqrt(var) : 0.0;
      char enob[16];
      if (sigma < 0.01) snprintf(enob, sizeof(enob), "> 16");
      else              snprintf(enob, sizeof(enob), "%.1f", log2(65536.0 / (sigma * 3.4641016)));
      replyLine(output, REPLY_QUERY, " Input noise %c     : %lu samples, mean (DC offset) %.1f counts, noise %.2f counts rms = %.1f dBFS, effective bits %s",
            ch == 0 ? 'L' : 'R', (unsigned long)nN, mean, sigma, sigma > 0.0 ? 20.0 * log10(sigma / 32768.0) : -999.0, enob);
    }
  }
  if (settings.q_bits == 16) replyLine(output, REPLY_QUERY, " Quantizer         : off (Bq16)");
  else                       replyLine(output, REPLY_QUERY, " Quantizer         : %u bit, step %u counts (Bq)", settings.q_bits, 1U << (16 - settings.q_bits));
  replyLine(output, REPLY_QUERY, " Output clipping   : %lu samples limited to 16 bit since the last i", (unsigned long)audio_clip_out);

  if (pressureInitialized) {
    // The driver counts everything since boot (good and bad readings, recoveries, EOC problems, conversion time)
    const MprStats st = mpr.stats();
    replyLine(output, REPLY_QUERY, "Pressure          : %.1f mmHg, zero %.0f counts (%s), last reading %lu counts, low-pass %s @ %.1f Hz", pressure_mmHg, mpr.zero(),
          pressureZeroOk ? "measured" : "NOT VERIFIED, nominal zero, send Qz", (unsigned long)pressureCounts, settings.p_lp_en ? "ON" : "OFF", settings.p_lp_fc);
    replyLine(output, REPLY_QUERY, "  Reading rate    : %u per second (Qr), output every %u-th = %.2f values per second (Lp)%s", settings.p_rate, settings.p_decim,
          (float)settings.p_rate / settings.p_decim, pressureRunning ? "" : ", not converting now");
    replyLine(output, REPLY_QUERY, "  MPR sensor      : %s, %lu good and %lu bad readings, %lu sensor resets, %lu I2C restarts, %lu dropped from the driver buffer",
          mpr.mode() == MprMode::EOC_INTERRUPT ? "EOC interrupt" : mpr.mode() == MprMode::STATUS_POLL ? "status polling" : "stopped",
          (unsigned long)st.good, (unsigned long)st.bad, (unsigned long)st.resets, (unsigned long)st.bus_restarts, (unsigned long)mpr.overruns());
    if (pressureSampleValid) replyLine(output, REPLY_QUERY, "  Pressure sample age: %lu ms", (unsigned long)((micros() - pressureSampleUs) / 1000U));
    if (lastMprError) replyLine(output, REPLY_QUERY, "  Last MPR error flags: 0x%04X, I2C result: %s",
                               (unsigned)lastMprError, MPR::i2cResultString(lastMprI2cStatus));
    if (st.good) replyLine(output, REPLY_QUERY, "                    conversion %lu..%lu us (mean %.0f us), EOC time-outs %lu, EOC low while ready %lu, early EOC %lu",
          (unsigned long)st.conv_min_us, (unsigned long)st.conv_max_us, st.conv_mean_us, (unsigned long)st.eoc_timeouts, (unsigned long)st.eoc_low_seen, (unsigned long)st.eoc_early);
    for (uint8_t b = 0; b < MPR::ERROR_BITS; b++) {
      if (st.err_hist[b]) replyLine(output, REPLY_QUERY, "                    %lu x %s (%s)", (unsigned long)st.err_hist[b], MPR::errorName(b), MPR::errorHint(b));
    }
  }

  if (batteryDisplayFresh()) replyLine(output, REPLY_QUERY, "Battery           : %.0f %%, %.2f V, %+.1f %%/hr, sample age %lu ms",
        batteryPercent, batteryVoltage, batteryChargeRate, (unsigned long)(millis() - batterySampleMs));
  else replyLine(output, REPLY_QUERY, "Battery           : %s", batterySampleValid ? "sample stale" : "sample unavailable");
  replyLine(output, REPLY_QUERY, " MAX17048         : %s, %lu driver failures since boot",
            !batteryGaugeInitialized ? "retrying" : batteryGaugeSettling ? "waiting for a fresh conversion" : "sampling",
            (unsigned long)batteryGaugeFailures);
  if (batteryLastFailure) replyLine(output, REPLY_QUERY, "  Last gauge failure: %s register 0x%02X (%d)",
                                    batteryLastFailure, (unsigned)batteryLastFailedRegister, batteryLastError);
  replyLine(output, REPLY_QUERY, " Battery policy   : %.2f V shutdown after %lu s, %.2f V restart, %lu invalid samples, VBUS %s",
        BATTERY_SHUTDOWN_VOLT, (unsigned long)(BATTERY_SHUTDOWN_HOLD_MS / 1000), BATTERY_RESTART_VOLT,
        (unsigned long)batterySampleErrors, VBUS_SENSE_PIN < 0 ? "unmonitored" : externalPowerPresent() ? "present" : "absent");
  replyLine(output, REPLY_QUERY, " Sensors          : MPRLS %s, ES8388/I2S %s, battery gauge %s, OLED %s",
        pressureInitialized ? "ready" : "not started", audioInitialized ? "ready" : "not started",
        batteryGaugeInitialized ? "yes" : "no", !oledReady ? "unavailable" : oledEnabled ? "on" : "off");

        replyLine(output, REPLY_QUERY, "Data output       : %s, nominal audio rows/s USB %.0f (Lsa%u), BLE %.0f (Lba%u)",
              data_reporting ? "ON" : "OFF", fsNow / settings.usb_decim, settings.usb_decim,
              fsNow / settings.ble_decim, settings.ble_decim);
  // Link rates and dropped lines since the previous i command (the totals since boot are in brackets)
  static uint32_t prevMs = 0, prevUsbBytes = 0, prevBleBytes = 0, prevUsbDrop = 0, prevBleDrop = 0;
  const uint32_t nowMs = millis();
  const float seconds = (prevMs != 0) ? (nowMs - prevMs) / 1000.0f : 0.0f;   // no rate at the first i
  const float usbKBs  = (seconds > 0.0f) ? (usb_bytes_sent - prevUsbBytes) / seconds / 1000.0f : 0.0f;
  const float bleKBs  = (seconds > 0.0f) ? (ble_bytes_sent - prevBleBytes) / seconds / 1000.0f : 0.0f;
  replyLine(output, REPLY_QUERY, "  USB             : %s, %u of %u bytes buffered, sending %.1f kB/s, %lu lines dropped since the last i (%lu in total)", (settings.data_out & DATA_OUT_USB) ? "on" : "off",
        (unsigned)usb_out_buff.available(), (unsigned)usb_out_buff.capacity(), usbKBs, (unsigned long)(usb_lines_dropped - prevUsbDrop), (unsigned long)usb_lines_dropped);
  if (ble_on) replyLine(output, REPLY_QUERY, "  BLE radio       : mode %s, transmit power advertising %d dBm, connection %d dBm", bleModeName(static_cast<uint8_t>(ble.getMode())),
                    (int)NimBLEDevice::getPower(PWR_ADV), (int)NimBLEDevice::getPower(PWR_CONN));
  replyLine(output, REPLY_QUERY, "  BLE             : radio %s, data link %s, %s, %u of %u bytes buffered, %.1f kB/s accepted by BLESerial, %lu lines dropped since the last i (%lu in total), %lu stall disconnects, name %s",
        bleShutdownIncomplete ? "shutdown incomplete" : !ble_on ? "STOPPED" : ble.isConnected() ? "connected" : "ON (advertising)", (settings.data_out & DATA_OUT_BLE) ? "on" : "off",
        blePeerClosing ? "closing peer" : ble_subscribed ? "subscribed" : "not subscribed",
        (unsigned)ble_out_buff.available(), (unsigned)ble_out_buff.capacity(), bleKBs, (unsigned long)(ble_lines_dropped - prevBleDrop), (unsigned long)ble_lines_dropped, (unsigned long)ble_stall_disconnects, ble_on ? activeBleName : settings.ble_name);
  if (bleLastRecoveryError) replyLine(output, REPLY_QUERY, "  BLE last recovery error: %s", bleLastRecoveryError);
  prevMs = nowMs;
  prevUsbBytes = usb_bytes_sent;
  prevBleBytes = ble_bytes_sent;
  prevUsbDrop = usb_lines_dropped;
  prevBleDrop = ble_lines_dropped;
  replyLine(output, REPLY_QUERY, "I2C               : clock %lu Hz, selected %lu Hz, failed ES8388 write tries since boot %lu",
            (unsigned long)(sharedI2cOnline ? Wire.getClock() : 0), (unsigned long)i2cClockHz(settings), (unsigned long)codec_i2c_errors);
  if (esp_sleep_get_wakeup_cause() != ESP_SLEEP_WAKEUP_UNDEFINED) {
    replyLine(output, REPLY_QUERY, " I2C pre-sleep     : SDA and SCL %s", sleepI2cPinsIsolated ? "isolated" : "not isolated");
    replyLine(output, REPLY_QUERY, " MPRLS pre-sleep   : EOC and RST %s", sleepPressurePinsIsolated ? "isolated" : "not isolated");
  }
  if (i2cRecovery.attempts) printI2cRecovery(output, REPLY_QUERY);
  if (lastCodecRegister >= 0) replyLine(output, REPLY_QUERY, "  Last ES8388 register write failure: 0x%02X, I2C status %d",
                                      (unsigned)lastCodecRegister, lastCodecStatus);
  else if (lastCodecOperation >= 0) replyLine(output, REPLY_QUERY, "  Last ES8388 operation failure: %s",
      lastCodecOperation == CODEC_MUTE ? "mute" : lastCodecOperation == CODEC_VOLUME ? "output volume" : "input gain");
  replyLine(output, REPLY_QUERY, "Peak service time since boot: pressure %lu us, OLED %lu us",
            (unsigned long)pressureServiceMaxUs, (unsigned long)oledServiceMaxUs);
  switch (oledSleepResult) {
    case OledSleepResult::Unavailable:
      replyLine(output, REPLY_QUERY, " OLED pre-sleep    : unavailable");
      break;
    case OledSleepResult::Acknowledged:
      replyLine(output, REPLY_QUERY, " OLED pre-sleep    : display-off and charge-pump-off commands acknowledged");
      break;
    case OledSleepResult::Failed:
      replyLine(output, REPLY_QUERY, " OLED pre-sleep    : display and charge pump shutdown failed (%d)", oledSleepError);
      break;
    case OledSleepResult::NotAttempted:
      break;
  }
  if (lastOledOperation) replyLine(output, REPLY_QUERY, "  OLED failures: %lu since boot, last %s (%d)",
                                  (unsigned long)oledFailures, lastOledOperation, lastOledError);
  replyLine(output, REPLY_QUERY, "Output losses: %lu replies, %lu firmware diagnostics, %lu BLE diagnostics",
            (unsigned long)replyDrops, (unsigned long)firmwareDiagnostics.dropped(), (unsigned long)bleDiagnostics.dropped());
  replyLine(output, REPLY_QUERY, "System Limits:");
  replyLine(output, REPLY_QUERY, "Audio");
  replyLine(output, REPLY_QUERY, " Audio sample rate : %.0f Hz, 16 bit, stereo (R1, R2, R4, R8, R16, R32, R48 kHz), blocks of %d frames = %.1f ms at the codec rate", fsNow, AUDIO_BLOCK_FRAMES, 1000.0f * AUDIO_BLOCK_FRAMES / (HW_KHZ(settings.fs_khz) * 1000.0f));
  replyLine(output, REPLY_QUERY, "                     R1, R2, R4: codec at 8 kHz, every 8th, 4th, 2nd frame kept; AA/Aa alias filter on/off");
  replyLine(output, REPLY_QUERY, " Input source      : a1 Line 1, a2 Line 2, a3 simulated tones, a4 simulated tones + white noise");
  replyLine(output, REPLY_QUERY, " HW input gain     : Gi<0-8>, 3 dB per step:");
  replyLine(output, REPLY_QUERY, "                     idx 0..8 = 0, 3, 6, 9, 12, 15, 18, 21, 24 dB = x1 .. x256");
  replyLine(output, REPLY_QUERY, " Output line       : o1 Line 1 (LOUT1/ROUT1), o2 Line 2 (LOUT2/ROUT2, headphone)");
  replyLine(output, REPLY_QUERY, " HW output gain    : Go<0-100>, setting/3 = reg 0..33, 1.5 dB per step:");
  replyLine(output, REPLY_QUERY, "                     -45.0 dB (reg 0) .. +4.5 dB (reg 33), Go+/Go- step %d", AUDIO_OUTPUT_VOLUME_STEP);
  replyLine(output, REPLY_QUERY, " Software gain     : Gs<%.1f-%.1f>, Gs+/Gs- step 3 dB", SW_GAIN_MIN, SW_GAIN_MAX);
  replyLine(output, REPLY_QUERY, " High-pass cutoff  : Fh<%.0f-%.0f Hz> at %.0f Hz sample rate", HP_CUTOFF_MIN_HZ, HP_CUTOFF_MAX_HZ(fsNow), fsNow);
  replyLine(output, REPLY_QUERY, " Low-pass cutoff   : Fl<%.0f-%.0f Hz>, high-pass must be below low-pass when both are on", LP_CUTOFF_MIN_HZ(fsNow), LP_CUTOFF_MAX_HZ(fsNow));
  replyLine(output, REPLY_QUERY, "                     Fh+/Fh-/Fl+/Fl- change the cutoff by a factor %.2f", FILTER_STEP_FACTOR);
  replyLine(output, REPLY_QUERY, " Subtraction gain  : Ng<%.1f-%.1f>", NOISE_LEFT_SCALE_MIN, NOISE_LEFT_SCALE_MAX);
  replyLine(output, REPLY_QUERY, " Audio decimation  : Lsa/Lba<1-%d> per link, LH<1-%d> playback sample and hold, Lh full-rate playback",
        AUDIO_DECIMATION_MAX, AUDIO_DECIMATION_MAX);
  replyLine(output, REPLY_QUERY, " Simulation        : Tl/Tr<%.0f-%.0f Hz>[,<amp>], Tn<amp>, amplitudes 0..%d peak counts", SIM_TONE_HZ_MIN, SIM_TONE_HZ_MAX, SIM_AMP_MAX);
  replyLine(output, REPLY_QUERY, "Battery            : low charge warning below %.0f %%", BATTERY_LOW_PERCENT);
  replyLine(output, REPLY_QUERY, "Pressure           : Qr<%d-%d> readings per second (recommended %d-%d), Qf<%.1f-%.1f Hz> at the current rate, Qc<%.1f-%.1f>, Lp<1-%d>",
        P_RATE_MIN, P_RATE_MAX, P_RATE_REC_MIN, P_RATE_REC_MAX, P_LP_FC_MIN, P_LP_FC_MAX(settings.p_rate), P_CAL_MIN, P_CAL_MAX, P_DECIM_MAX);
  audio_clip_out = 0;
  audio_peak_l = 0;                                // a new measurement interval starts with every i
  audio_peak_r = 0;
  audio_clip_in = 0;
}

constexpr char HELP_BORDER[] = "===================================================================================";
constexpr char HELP_ROWS[][sizeof(HELP_BORDER)] = {
  "| GENERAL COMMANDS                       | DATA AND START/STOP                    |",
  "|----------------------------------------|----------------------------------------|",
  "| ?: show this help                      | z: toggle reporting on selected links  |",
  "| s: show current settings               | zS / zs: USB telemetry on / off        |",
  "| i: show boot report, status, limits    | zB / zb: BLE telemetry on / off        |",
  "| x: reboot                              | zA / za: both links on / off           |",
  "| Button: tap to change display page     | .: toggle measurement                  |",
  "|  hold 2 s and release to sleep         | >: start measurement                   |",
  "|  press again to wake                   | <: stop measurement                    |",
  "| l / l<0-5>: show / set logger level    | H: show data field headers             |",
  "|  0 debug, 1 info, 2 warning, 3 error   | A / A0 / A1: show / disable / enable   |",
  "|  4 critical, 5 none                    |  acquisition autostart at boot         |",
  "|========================================|========================================|",
  "| PERSISTENCE                            | MODE                                   |",
  "|----------------------------------------|----------------------------------------|",
  "| Ps: save NVS settings                  | m: show selected and active mode       |",
  "| Pl: load NVS settings                  | m0: audio and pressure off             |",
  "| Pd: print NVS settings                 | m1: pressure only                      |",
  "| Pc: clear NVS settings                 | m2: audio only                         |",
  "| Pr / Pr1: factory defaults             | m3: audio and pressure                 |",
  "| Pr2 stethoscope, Pr3 mic, Pr4 tones    |                                        |",
  "|========================================|========================================|",
  "| AUDIO INPUT SOURCE                     | AUDIO OUTPUT LINE                      |",
  "|----------------------------------------|----------------------------------------|",
  "| a1: Line 1 (electret + amplifier)      | o1: Line 1 (line out)                  |",
  "| a2: Line 2 (jack microphone)           | o2: Line 2 (headphone)                 |",
  "| a3: simulated tones L and R            |                                        |",
  "| a4: simulated tones + white noise      |                                        |",
  "|========================================|========================================|",
  "| ENGINEERING: AUDIO SAMPLING            | R<1|2|4|8|16|32|48>: sample rate, kHz  |",
  "|----------------------------------------|  codec 8 kHz at R1/R2/R4, frames kept  |",
  "| AA: alias filter ON, Aa: OFF (aliases) | Bq<1-16>: quantizer bits, 16 = off     |",
  "|========================================|========================================|",
  "| ENGINEERING: AUDIO FILTERS             | ENGINEERING: L-R SUBTRACTION           |",
  "|----------------------------------------|----------------------------------------|",
  "| FH[Hz]: high-pass ON (+ set Hz)        | N<0|1|2>: subtraction mode             |",
  "| Fh: OFF, Fh<Hz>: set Hz only           |  1 result in both ears                 |",
  "| Fh+ / Fh-: step high-pass up/down      |  2 left original, right result         |",
  "| FL[Hz]: low-pass ON (+ set Hz)         | Ng<x>: gain on left (background)       |",
  "| Fl: OFF, Fl<Hz>: set Hz only           | Nb<x>: bias in counts                  |",
  "| Fl+ / Fl-: step low-pass up/down       |  result = R - Ng*L + Nb                |",
  "|========================================|========================================|",
  "| ENGINEERING: AUDIO GAIN                | ENGINEERING: SIMULATION (a3, a4)       |",
  "|----------------------------------------|----------------------------------------|",
  "| Gi<0-8> / Gi+ / Gi-: HW input gain     | Tl<Hz>[,<amp>]: left tone              |",
  "| Go<0-100> / Go+ / Go-: HW output gain  | Tr<Hz>[,<amp>]: right tone             |",
  "| Gs<x> / Gs+ / Gs-: software gain       | Tn<amp>: white noise, both channels    |",
  "|                                        |  amp = peak counts, 0..32767           |",
  "|========================================|========================================|",
  "| ENGINEERING: PRESSURE                  | Qr<1-100>: readings per second         |",
  "|----------------------------------------|  default 20, recommended 20-50         |",
  "| Q / Qs: pressure reading / settings    | Qz: zero now, cuff open to air         |",
  "| QF[Hz]: low-pass ON (+ set Hz)         | Qc<x>: calibration factor, 0.5 to 2    |",
  "| Qf: OFF, Qf<Hz>: set Hz only           |  mmHg = (reading - zero) / Qc          |",
  "|  first order, 0.1 to 0.4 x Qr          | Lp<1-255>: select every nth reading    |",
  "|========================================|========================================|",
  "| ENGINEERING: OLED                      | ENGINEERING: AUDIO PLAYBACK            |",
  "|----------------------------------------|----------------------------------------|",
  "| O / o: OLED on / off (this session)    | LH / LH<1-255>: playback sample hold   |",
  "| Oc / Oc<0-255>: show / set contrast    | Lh: audio playback at full rate        |",
  "|========================================|========================================|",
  "| LINK: I2C                              | Lir: restart the shared I2C bus        |",
  "|----------------------------------------| Li / LI: I2C 100 / 400 kHz             |",
  "|========================================|========================================|",
  "| LINK: USB                              | Lsa / Lsa<n>: decimation 1..255        |",
  "|----------------------------------------| Lsu / Lsu<bytes/s>: throughput est.    |",
  "| Ls<baud>: 9600..2000000, at boot       |  500..4000000 bytes/s                  |",
  "|  ignored by native USB CDC             | Lsr: nominal audio and pressure rates  |",
  "| Lss: transport status                  |                                        |",
  "|========================================|========================================|",
  "| LINK: BLUETOOTH                        | Lbm<0-3>: BLE link mode, restarts rad  |",
  "|----------------------------------------|  0 Fast, 1 LowPower,                   |",
  "| Lb / LB: BLE stop / start (default off)|  2 LongRange, 3 Balanced (default)     |",
  "| Lbn<name>: 1-21 ASCII, next radio start| Lba / Lba<n>: decimation 1..255        |",
  "| Lbp<dBm>: TX power, -24..+9 dBm        | Lbu / Lbu<bytes/s>: throughput est.    |",
  "| Lbpd: restore mode power, restarts rad |  500..4000000 bytes/s                  |",
  "| Lbs: transport status                  | Lbr: show nominal row rates            |",
  "===================================================================================",
  "| Save settings with Ps to restore them at boot.                                  |",
};

static_assert((sizeof(HELP_ROWS) / sizeof(HELP_ROWS[0]) + 3) * (sizeof(HELP_BORDER) + 5) <= REPLY_BYTES,
              "The full prefixed help reply must fit");

void helpMenu(Print &output) {
  replyLine(output, REPLY_QUERY, "%s", HELP_BORDER);
  replyLine(output, REPLY_QUERY, "| %-56s %22s |", "MediBrick Stethoscope Firmware", "v" STR(APP_VERSION));
  replyLine(output, REPLY_QUERY, "%s", HELP_BORDER);
  for (const auto &row : HELP_ROWS) replyLine(output, REPLY_QUERY, "%s", row);
}

// ===================== INITIALIZING (mode, start and stop of the subsystems, setup) =====================

void setAppMode(int newMode) {
  bool pressureReady = pressureInitialized;
  bool audioReady = audioInitialized;

  if (newMode == APP_MODE_PRESSURE || newMode == APP_MODE_BOTH) {
    pressureReady = ensurePressureReady();
  }

  if (newMode == APP_MODE_STETHOSCOPE || newMode == APP_MODE_BOTH) {
    audioReady = ensureAudioReady();
  }

  int resolvedMode = APP_MODE_UNAVAILABLE;
  if (newMode == APP_MODE_OFF) {
    resolvedMode = APP_MODE_OFF;
  } else if (newMode == APP_MODE_BOTH) {
    if (pressureReady && audioReady) resolvedMode = APP_MODE_BOTH;
    else if (pressureReady) resolvedMode = APP_MODE_PRESSURE;
    else if (audioReady) resolvedMode = APP_MODE_STETHOSCOPE;
  } else if (newMode == APP_MODE_PRESSURE) {
    if (pressureReady) {
      resolvedMode = APP_MODE_PRESSURE;
    } else {
      audioReady = audioReady || ensureAudioReady();
      if (audioReady) resolvedMode = APP_MODE_STETHOSCOPE;
    }
  } else if (newMode == APP_MODE_STETHOSCOPE) {
    if (audioReady) {
      resolvedMode = APP_MODE_STETHOSCOPE;
    } else {
      pressureReady = pressureReady || ensurePressureReady();
      if (pressureReady) resolvedMode = APP_MODE_PRESSURE;
    }
  }

  if (resolvedMode != APP_MODE_STETHOSCOPE && resolvedMode != APP_MODE_BOTH) {
    shutdownAudio();
  }

  appMode = resolvedMode;
  if (!applyRunState()) {
    shutdownAudio();
    appMode = pressureReady || ensurePressureReady() ? APP_MODE_PRESSURE : APP_MODE_UNAVAILABLE;
    measurement_running = measurement_running && appMode == APP_MODE_PRESSURE;
    applyPressureRunState();
  }
  lastOledMs = 0;
  updateOLED = true;

  if (appMode != newMode) {
    LOGW("Requested mode unavailable; using available subsystem");
  }

}

bool modeUsesAudio(int mode) {
  return mode == APP_MODE_STETHOSCOPE || mode == APP_MODE_BOTH;
}

bool modeUsesPressure(int mode) {
  return mode == APP_MODE_PRESSURE || mode == APP_MODE_BOTH;
}

void applyPressureRunState() {
  // The pressure sensor converts only while measuring and while the mode includes it. Every change starts it fresh:
  // empty reading buffer, low-pass started with the first reading, error counters compared from now on.
  mpr.stop();
  pressureRunning = measurement_running && pressureInitialized && modeUsesPressure(appMode);
  pressureSampleValid = false;
  publishPressureTelemetry(0.0f, false, 0);
  pressureFilterValid = false;
  pressureErrActive = false;
  pressureEpisodeBad = 0;
  if (pressureRunning) {
    mpr.clear();
    pressureDecimCount = 0;
    for (auto &decimator : pressureLinkDecimators) decimator = {};
    mpr.start(P_RATE_INTERVAL_US(settings.p_rate));
    pressureRateRunning = settings.p_rate;
    pressureStatsPrev = mpr.stats();
    pressureCheckMs = millis();
  }
}

// Audio and pressure only run while measuring and while the mode includes them.
bool applyRunState() {
  const bool audioReady = audioSetRunning(measurement_running && modeUsesAudio(appMode));
  if (audioReady || !measurement_running) applyPressureRunState();
  return audioReady;
}

bool audioHardwareChanges(const Settings &next) {
  const uint8_t adc = next.in_src == IN_SRC_LINE2 ? ES8388_ADC_SEL_LINE2 : ES8388_ADC_SEL_LINE1;
  const uint8_t dac = next.out_line == 1 ? ES8388_DAC_PWR_LINE1 : ES8388_DAC_PWR_LINE2;
  return HW_KHZ(next.fs_khz) != i2s_fs_khz || next.out_vol != codec_out_vol ||
         next.in_vol != codec_in_vol || adc != codec_adc_sel || dac != codec_dac_power;
}

const char *applyAudioSettings() {
  const uint8_t clockKHz = HW_KHZ(settings.fs_khz);
  if (clockKHz != i2s_fs_khz) {
    // Both channels are stopped. If only TX changes, rollback recreates the pair.
    i2s_std_clk_config_t clock = I2S_STD_CLK_DEFAULT_CONFIG((uint32_t)clockKHz * 1000);
    const esp_err_t txResult = i2s_channel_reconfig_std_clock(i2s_tx, &clock);
    if (txResult != ESP_OK) {
      LOGE("I2S TX clock change failed (%d)", txResult);
      return "I2S TX clock";
    }
    const esp_err_t rxResult = i2s_channel_reconfig_std_clock(i2s_rx, &clock);
    if (rxResult != ESP_OK) {
      LOGE("I2S RX clock change failed (%d)", rxResult);
      return "I2S RX clock";
    }
    i2s_fs_khz = clockKHz;
    audio_gap_us_max = audio_proc_us_max = 0;
  }
  if (settings.out_vol != codec_out_vol) {
    if (!codecWrite(CODEC_VOLUME, settings.out_vol)) return "ES8388 output volume";
    codec_out_vol = settings.out_vol;
  }
  if (settings.in_vol != codec_in_vol) {
    if (!codecWrite(CODEC_IN_VOLUME, settings.in_vol)) return "ES8388 input gain";
    codec_in_vol = settings.in_vol;
  }
  return applyRouting() ? nullptr : "ES8388 routing";
}

bool applyMeasurementSettings(Print &output, const Settings &next, int targetMode, bool run) {
  if (const char *error = settingsError(next)) {
    replyLine(output, LOG_LEVEL_ERROR, "Rejected: %s", error);
    return false;
  }
  if (modeUsesPressure(targetMode) && !ensurePressureReady()) {
    lastSettingsFailure = "MPRLS initialization";
    lastSettingsRollbackIncomplete = false;
    replyLine(output, LOG_LEVEL_ERROR, "%s failed. Previous settings and run state retained.", lastSettingsFailure);
    return false;
  }

  const Settings previous = settings;
  const int previousMode = appMode;
  const bool previouslyRunning = measurement_running;
  const bool hadAudio = audioInitialized;
  const bool wantsAudio = modeUsesAudio(targetMode);
  const bool runAudio = wantsAudio && run;
  const bool stopAudio = hadAudio && !audio_task_exit && (audio_running || audio_run_req) &&
                         (!runAudio || audioHardwareChanges(next));
  const char *failure = nullptr;
  if (stopAudio && !audioSetRunning(false)) {
    failure = "audio stop";
  } else {
    publishSettings(next);
    if (wantsAudio) {
      if (hadAudio && !audio_task_exit) failure = applyAudioSettings();
      else if (!ensureAudioReady()) failure = "audio initialization";
      if (!failure && (audio_running != runAudio || audio_run_req != runAudio) && !audioSetRunning(runAudio))
        failure = runAudio ? "audio start" : "audio stop";
    } else if (hadAudio && !shutdownAudio()) {
      failure = "audio shutdown";
    }
    if (!failure && next.fast_i2c != previous.fast_i2c && !setSharedI2cClock(i2cClockHz(next))) {
      failure = "I2C clock change";
    }
  }

  if (failure) {
    // Reload the previous codec and I2S configuration even if only one write failed.
    const bool releasedAudio = shutdownAudio();
    publishSettings(previous);
    const bool restored = releasedAudio && (!hadAudio ||
        (ensureAudioReady() && (!previouslyRunning || !modeUsesAudio(previousMode) || audioSetRunning(true))));
    if (!restored) {
      shutdownAudio();
      appMode = modeUsesPressure(previousMode) && pressureInitialized ? APP_MODE_PRESSURE : APP_MODE_UNAVAILABLE;
      measurement_running = previouslyRunning && appMode == APP_MODE_PRESSURE;
    }
    lastSettingsFailure = failure;
    lastSettingsRollbackIncomplete = !restored;
    updateOLED = true;
    replyLine(output, LOG_LEVEL_ERROR, "%s failed. %s", failure, restored
              ? "Previous settings and run state restored."
              : "Previous settings retained. Audio recovery incomplete.");
    return false;
  }

  appMode = targetMode;
  measurement_running = run;
  if (pressureInitialized && settings.p_cal != previous.p_cal) mpr.setCal(1.0f / settings.p_cal);
  if (targetMode != previousMode || run != previouslyRunning ||
      (pressureRunning && settings.p_rate != pressureRateRunning)) {
    applyPressureRunState();
  } else if (settings.p_cal != previous.p_cal) {
    pressureSampleValid = pressureFilterValid = false;
    publishPressureTelemetry(0.0f, false, 0);
  }
  if (settings.oled_contrast != previous.oled_contrast && oledReady && oledEnabled) applyOledContrast();
  updateOLED = true;
  return true;
}

bool commitSettings(Print &output, const Settings &next) {
  return applyMeasurementSettings(output, next, appMode, measurement_running);
}

bool commitModeSettings(Print &output, const Settings &next, bool run) {
  return applyMeasurementSettings(output, next, next.mode, run);
}

void applyProfileClock(Settings &next) {
  profileClock = {};
  const uint32_t requested = i2cClockHz(next);
  const bool applied = sharedI2cOnline ? setSharedI2cClock(requested) : startSharedI2c(requested);
  if (applied) return;
  next.fast_i2c = false;
  const bool recovered = sharedI2cOnline ? setSharedI2cClock(I2C_DEFAULT_HZ) : startSharedI2c(I2C_DEFAULT_HZ);
  profileClock = {"I2C clock configuration", recovered};
  if (recovered) LOGW("Profile I2C clock failed; using the 100 kHz default");
  else           LOGE("Profile I2C clock failed at the requested and default speeds");
}

void applyProfileOled(bool atBoot, uint8_t previousContrast) {
  profileOled = {};
  if (atBoot || !oledReady) oledReady = initOLED();
  else if (oledEnabled && settings.oled_contrast != previousContrast) applyOledContrast();
  if (oledReady) return;

  Settings fallback = settings;
  fallback.oled_contrast = OLED_DEFAULT_CONTRAST;
  publishSettings(fallback);
  oledReady = initOLED();
  profileOled = {"OLED initialization or contrast", oledReady};
}

void useFactoryAudioSettings(Settings &next) {
  Settings factory{};
  setDefaults(factory);
  next.fs_khz = factory.fs_khz;
  next.in_src = factory.in_src;
  next.out_line = factory.out_line;
  next.in_vol = factory.in_vol;
  next.out_vol = factory.out_vol;
  // Keep valid DSP choices and adapt cutoffs to the fallback sample rate.
  sanitizeSettings(next);
}

void applyProfileDevices(Settings next, bool run, bool atBoot) {
  profilePressure = {};
  profileAudio = {};
  const Settings previous = settings;
  const int previousMode = appMode;
  const bool previouslyRunning = measurement_running;
  const bool wantsPressure = modeUsesPressure(next.mode);
  const bool wantsAudio = modeUsesAudio(next.mode);
  const bool runAudio = run && wantsAudio;
  const bool reconfigureAudio = audioInitialized && wantsAudio && audioHardwareChanges(next);
  const bool mustStopAudio = audioInitialized && (audio_running || audio_run_req) && (!runAudio || reconfigureAudio);
  const bool audioStopped = !mustStopAudio || audioSetRunning(false);

  if (!atBoot) applyProfileClock(next);
  publishSettings(next);
  applyProfileOled(atBoot, previous.oled_contrast);

  bool pressureReady = wantsPressure && ensurePressureReady() && mpr.setCal(1.0f / settings.p_cal);
  if (wantsPressure && !pressureReady) {
    Settings factory{};
    setDefaults(factory);
    Settings fallback = settings;
    fallback.p_rate = factory.p_rate;
    fallback.p_lp_en = factory.p_lp_en;
    fallback.p_lp_fc = factory.p_lp_fc;
    fallback.p_cal = factory.p_cal;
    publishSettings(fallback);
    pressureReady = ensurePressureReady() && mpr.setCal(1.0f / settings.p_cal);
    profilePressure = {"MPRLS initialization or calibration", pressureReady};
  }

  bool audioReady = false;
  if (wantsAudio) {
    const char *failure = !audioStopped ? "audio stop" :
        audioInitialized && !audio_task_exit ? applyAudioSettings() :
        ensureAudioReady() ? nullptr : "audio initialization";
    if (!failure && (audio_running != runAudio || audio_run_req != runAudio) && !audioSetRunning(runAudio))
      failure = runAudio ? "audio start" : "audio stop";
    if (failure) {
      const bool released = shutdownAudio();
      Settings fallback = settings;
      useFactoryAudioSettings(fallback);
      publishSettings(fallback);
      audioReady = released && ensureAudioReady() && audioSetRunning(runAudio);
      if (!audioReady) shutdownAudio();
      profileAudio = {failure, audioReady};
    } else {
      audioReady = true;
    }
  } else if (!shutdownAudio()) {
    profileAudio = {"audio shutdown", false};
  }

  const int availableMode = (audioReady ? APP_MODE_STETHOSCOPE : 0) |
                            (pressureReady ? APP_MODE_PRESSURE : 0);
  appMode = next.mode == APP_MODE_OFF ? APP_MODE_OFF :
            availableMode ? availableMode : APP_MODE_UNAVAILABLE;
  measurement_running = run && availableMode != 0;
  if (appMode != previousMode || measurement_running != previouslyRunning ||
      (pressureRunning && settings.p_rate != pressureRateRunning)) {
    applyPressureRunState();
  } else if (settings.p_cal != previous.p_cal) {
    pressureSampleValid = pressureFilterValid = false;
    publishPressureTelemetry(0.0f, false, 0);
  }
  lastOledMs = 0;
  updateOLED = true;
}

bool readCodecRegister(uint8_t address, uint8_t &value) {
  Wire.beginTransmission(MY_ES8388ADDR);
  const bool queued = Wire.write(address) == 1;
  if (Wire.endTransmission(!queued) != 0 || !queued) return false;
  if (Wire.requestFrom(uint8_t{MY_ES8388ADDR}, size_t{1}) != 1) return false;
  const int byte = Wire.read();
  if (byte < 0) return false;
  value = static_cast<uint8_t>(byte);
  return true;
}

void captureCodecSleepRegisters() {
  codecSleepRegisters.captured = true;
  codecSleepRegisters.readMask = 0;
  if (!sharedI2cOnline) return;

  const uint16_t previousTimeout = Wire.getTimeOut();
  Wire.setTimeOut(I2C_RECOVERY_PROBE_TIMEOUT_MS);
  for (size_t i = 0; i < CODEC_POWER_REG_COUNT; ++i) {
    if (readCodecRegister(CODEC_POWER_FIRST_REG + i, codecSleepRegisters.values[i])) {
      codecSleepRegisters.readMask |= 1U << i;
    }
  }
  Wire.setTimeOut(previousTimeout);
}

bool checkCodecAfterI2cRestart() {
  uint8_t adc = 0, dac = 0, mute = 0;
  const bool responding = readCodecRegister(ES8388_ADCCONTROL2_REG, adc);
  if (!audioInitialized) {
    i2cRecovery.codec = responding ? "responding (idle)" : "unavailable";
    return responding;
  }
  const bool wasRunning = audio_run_req;
  if (responding && adc == codec_adc_sel &&
      readCodecRegister(ES8388_DACPOWER_REG, dac) && dac == codec_dac_power &&
      readCodecRegister(ES8388_DACCONTROL3_REG, mute) &&
      static_cast<bool>(mute & ES8388_DAC_MUTE_BIT) == !wasRunning) {
    i2cRecovery.codec = "route and mute retained";
    return true;
  }
  const bool stopped = shutdownAudio();
  if (responding && stopped && ensureAudioReady() && (!wasRunning || audioSetRunning(true))) {
    i2cRecovery.codec = "restored";
    return true;
  }
  if (audioInitialized) shutdownAudio();
  appMode = modeUsesPressure(appMode) && pressureInitialized ? APP_MODE_PRESSURE : APP_MODE_UNAVAILABLE;
  measurement_running = measurement_running && appMode == APP_MODE_PRESSURE;
  i2cRecovery.codec = "audio unavailable";
  return false;
}

bool checkGaugeAfterI2cRestart() {
  if (batteryGaugeInitialized) {
    uint16_t config = 0, hibernate = 0;
    if (!readGaugeWord(MAX17043_CONFIG, config) || !readGaugeWord(MAX17048_HIBRT, hibernate)) {
      batteryGaugeInitialized = batteryGaugeSettling = false;
      batteryGaugeAttemptMs = millis();
      invalidateBatterySample();
    } else if (!(config & MAX17043_CONFIG_SLEEP) && hibernate == MAX17048_HIBRT_DISHIB) {
      i2cRecovery.gauge = "configuration retained";
      return true;
    } else {
      initBatteryGauge();
    }
  } else {
    initBatteryGauge();
  }
  i2cRecovery.gauge = batteryGaugeInitialized ? "restored, waiting for sample" : "retrying";
  return batteryGaugeInitialized;
}

bool verifySharedI2c() {
  sharedI2cCheckPending = false;
  if (!i2cRecovery.reopened) return false;
  const uint16_t previousTimeout = Wire.getTimeOut();
  Wire.setTimeOut(I2C_RECOVERY_PROBE_TIMEOUT_MS);

  // The MPR driver owns its recovery ladder. Its callback only restarts Wire,
  // and this check runs after update() returns.
  const int status = Wire.requestFrom(uint8_t{MPR_I2C_ADDRESS}, size_t{1}) == 1 ? Wire.read() : -1;
  const bool pressureOk = status >= 0 && (status & MPR::ST_POWERED) &&
                         !(status & (MPR::ST_INVALID | MPR::ST_INTEGRITY));
  i2cRecovery.pressure = pressureOk ? "responding" : "unavailable";
  if (!i2cRecovery.automatic && pressureRunning) applyPressureRunState();
  else mpr.clear();

  const bool codecOk = checkCodecAfterI2cRestart();
  const bool gaugeOk = checkGaugeAfterI2cRestart();
  oledReady = initOLED();
  i2cRecovery.oled = oledReady ? (oledEnabled ? "restored" : "restored, off") : "retrying";
  Wire.setTimeOut(previousTimeout);
  updateOLED = true;
  return pressureOk && codecOk && gaugeOk && oledReady;
}

void printI2cRecovery(Print &output, int level) {
  replyLine(output, level, "I2C recovery (%s): %s, %lu attempts, %lu controller failures",
            i2cRecovery.automatic ? "MPRLS" : "Lir",
            !i2cRecovery.reopened ? "controller restart failed" : sharedI2cCheckPending ? "peripheral checks pending" : "controller reopened",
            (unsigned long)i2cRecovery.attempts, (unsigned long)i2cRecovery.controllerFailures);
  if (i2cRecovery.linesSampled) replyLine(output, level, "  Released bus: SDA %s, SCL %s",
                                         i2cRecovery.sdaHigh ? "high" : "low", i2cRecovery.sclHigh ? "high" : "low");
  if (i2cRecovery.reopened && !sharedI2cCheckPending)
    replyLine(output, level, "  MPRLS %s | ES8388 %s | MAX17048 %s | OLED %s",
              i2cRecovery.pressure, i2cRecovery.codec, i2cRecovery.gauge, i2cRecovery.oled);
}

bool startMeasurement() {
  if (appMode == APP_MODE_OFF || appMode == APP_MODE_UNAVAILABLE) return false;
  measurement_running = true;
  if (!applyRunState()) {
    measurement_running = false;
    return false;
  }
  updateOLED = true;
  return true;
}

void stopMeasurement() {
  measurement_running = false;
  applyRunState();
  publishPressureTelemetry(0.0f, false, 0);
  updateOLED = true;
}

// ===================== COMMANDS =====================

// Radio actions and reboot run after the issuing reply has had a chance to
// drain. New telemetry is paused during this bounded window.
void serviceReplyAction() {
  const auto action = replyAction.load();
  if (action == ReplyAction::None) return;
  const bool sleeping = action == ReplyAction::Sleep;
  const uint32_t now = millis();
  if (!actionClosingPeer) {
    const bool replyingOverBle = (sleeping || actionSource == CommandSource::Ble) && bleSessionReady();
    const bool waiting = ((sleeping || actionSource == CommandSource::Usb) && Serial && usb_out_buff.available()) ||
                         (replyingOverBle && (ble_out_buff.available() || ble.getTxUsed()));
    if (waiting) actionReplyBusyMs = now;
    // Host queue drain can precede delivery of the ATT write response and final notification.
    const uint32_t settleMs = std::clamp<uint32_t>((ble.getWindowBaselineUs() + 499) / 500, 50, 250);
    if (now - actionStartedMs < REPLY_DRAIN_MS &&
        (waiting || (replyingOverBle && now - actionReplyBusyMs < settleMs))) return;
    if (sleeping && !sleepForLowBattery && oledReady && oledEnabled &&
        oledFrameOffset < OLED_FRAME_BYTES && now - actionStartedMs < OLED_SLEEP_NOTICE_MS) return;
    if (sleeping && sleepForLowBattery && !batteryStartupBlocked &&
        (!sampleBattery() || batteryVoltage > BATTERY_SHUTDOWN_VOLT || externalPowerPresent())) {
      batteryLowTracking = false;
      cancelDeepSleep("low battery condition cleared or reading unavailable");
      return;
    }
    if (sleeping && !sleepForLowBattery && digitalRead(MY_BUTTON) == LOW) {
      if (now - actionStartedMs >= BUTTON_RELEASE_WAIT_MS) cancelDeepSleep("wake button held");
      return;
    }
    if (waiting) LOGW("Command reply drain timed out");
    if (ble_on && ble.isConnected()) {
      actionClosingPeer = true;
      actionStartedMs = now;
      if (!ble.disconnectClient()) LOGW("BLE peer disconnect request failed");
      return;
    }
  }
  if (actionClosingPeer && ble.isConnected()) {
    if (now - actionStartedMs < BLE_PEER_CLOSE_MS) return;
    if (sleeping && !sleepForLowBattery) {
      cancelDeepSleep("BLE peer did not disconnect");
      return;
    }
    LOGW("BLE peer disconnect timed out, stopping the host");
  }
  bleStop();
  if (sleeping) {
    if (bleShutdownIncomplete && !sleepForLowBattery) cancelDeepSleep("BLE host shutdown incomplete");
    else finishDeepSleep();
    return;
  }
  if (action == ReplyAction::Reboot) {
    stopAcquisitionForShutdown();
    ESP.restart();
    return;
  }
  if (action == ReplyAction::ApplyProfileRadio) applyProfileRadio();
  if (action == ReplyAction::RestartBle && settings.ble_en) bleStart();
  replyAction = ReplyAction::None;
}

void handleGeneralCommand(char c, Print &output, CommandSource source) {
  switch (c) {
    case '.':
      if (measurement_running) { stopMeasurement(); replyLine(output, LOG_LEVEL_INFO, "Stopped"); }
      else if (startMeasurement()) replyLine(output, LOG_LEVEL_INFO, "Started");
      else replyLine(output, LOG_LEVEL_ERROR, "Nothing to start in mode %s, use m1, m2 or m3", modeName(appMode));
      break;
    case '>':
      if (measurement_running) replyLine(output, LOG_LEVEL_INFO, "Already running");
      else if (startMeasurement()) replyLine(output, LOG_LEVEL_INFO, "Started");
      else replyLine(output, LOG_LEVEL_ERROR, "Nothing to start in mode %s, use m1, m2 or m3", modeName(appMode));
      break;
    case '<':
      if (!measurement_running) replyLine(output, LOG_LEVEL_INFO, "Already stopped");
      else                      { stopMeasurement(); replyLine(output, LOG_LEVEL_INFO, "Stopped"); }
      break;
    case '?': helpMenu(output); break;
    case 'H': printTelemetryHeaders(output); break;
    case 's': printAllSettings(output); break;
    case 'i': printSystemInfo(output); break;
    case 'm': replyLine(output, REPLY_QUERY, "Mode m%u (%s), active %s", settings.mode, modeName(settings.mode), modeName(appMode)); break;
    case 'A': replyLine(output, REPLY_QUERY, "Autostart A%u (%s)", settings.autostart ? 1u : 0u, settings.autostart ? "on" : "off"); break;
    case 'l': replyLine(output, REPLY_QUERY, "Log level %u", settings.log_level); break;
    case 'O': setOledPower(output, true); break;
    case 'o': setOledPower(output, false); break;
    case 'Q':
      if (!pressureSampleFresh()) {
        replyLine(output, REPLY_QUERY, "Pressure unavailable (%s)", pressureRunning ? "no fresh sample" : "measurement stopped");
      } else {
        replyLine(output, REPLY_QUERY, "Pressure %.1f mmHg, %lu counts", pressure_mmHg, (unsigned long)pressureCounts);
      }
      break;
    case 'z':
      data_reporting = !data_reporting;
      if (data_reporting && settings.data_out == 0) settings.data_out = DATA_OUT_ALL;   // no link selected: use all
      replyLine(output, LOG_LEVEL_INFO, "Data reporting: %s, USB %s, BLE %s", data_reporting ? "ON" : "OFF",
            (settings.data_out & DATA_OUT_USB) ? "on" : "off", (settings.data_out & DATA_OUT_BLE) ? "on" : "off");
      break;
    case 'x':
      replyLine(output, LOG_LEVEL_INFO, "Rebooting");
      scheduleReplyAction(ReplyAction::Reboot, source);
      break;
    default:
      replyLine(output, LOG_LEVEL_ERROR, "Unknown command '%c', ? for help", c);
      break;
  }
}

// Cutoff step: multiply/divide by a factor, at least 1 Hz, kept inside the valid range
float stepCutoff(float fc, int direction, float minHz, float maxHz) {
  float n = (direction > 0) ? fmaxf(fc * FILTER_STEP_FACTOR, fc + 1.0f)
                            : fminf(fc / FILTER_STEP_FACTOR, fc - 1.0f);
  return clampf(roundf(n), minHz, maxHz);
}

// F: FH/Fh high-pass, FL/Fl low-pass. Upper case: on, lower case: off.
// No number: switch. Number: upper case sets the cutoff and switches on, lower case sets the cutoff only. + / - step the cutoff.
void handleFilterCommand(const char *cmd, Print &output) {
  const char kind = cmd[1];
  const bool hp = (kind == 'H' || kind == 'h');
  const bool lp = (kind == 'L' || kind == 'l');
  if (!hp && !lp) { replyLine(output, LOG_LEVEL_ERROR, "Usage: FH/Fh high-pass, FL/Fl low-pass, see ? for details"); return; }
  const bool upper = (kind == 'H' || kind == 'L');
  const char *arg = cmd + 2;
  Settings next = settings;
  bool &en = hp ? next.hp_en : next.lp_en;
  float &fc = hp ? next.hp_fc : next.lp_fc;
  const float fs = settings.fs_khz * 1000.0f;
  const float minHz = hp ? HP_CUTOFF_MIN_HZ : LP_CUTOFF_MIN_HZ(fs);
  const float maxHz = hp ? HP_CUTOFF_MAX_HZ(fs) : LP_CUTOFF_MAX_HZ(fs);

  if (*arg == '\0') {
    en = upper;
  } else if ((arg[0] == '+' || arg[0] == '-') && arg[1] == '\0') {
    fc = stepCutoff(fc, arg[0] == '+' ? +1 : -1, minHz, maxHz);
  } else {
    double v[1];
    if (parseNumbers(arg, v, 1) != 1) { replyLine(output, LOG_LEVEL_ERROR, "Usage: %s[Hz], %s+, %s-", hp ? "FH/Fh" : "FL/Fl", hp ? "Fh" : "Fl", hp ? "Fh" : "Fl"); return; }
    if (v[0] < minHz || v[0] > maxHz) { replyLine(output, LOG_LEVEL_INFO, "Rejected: %s cutoff must be %.0f..%.0f Hz", hp ? "high-pass" : "low-pass", minHz, maxHz); return; }
    fc = (float)v[0];
    if (upper) en = true;
  }
  if (!commitSettings(output, next)) return;
  if (hp) replyLine(output, LOG_LEVEL_INFO, "High-pass filter = %s @ %.1f Hz", settings.hp_en ? "ON" : "OFF", settings.hp_fc);
  else    replyLine(output, LOG_LEVEL_INFO, "Low-pass filter = %s @ %.1f Hz",  settings.lp_en ? "ON" : "OFF", settings.lp_fc);
}

// G: Gi hardware input gain, Go hardware output gain, Gs software gain
void handleGainCommand(const char *cmd, Print &output) {
  const char kind = cmd[1];
  const char *arg = cmd + 2;
  const bool step = ((arg[0] == '+' || arg[0] == '-') && arg[1] == '\0');
  const int dir = (arg[0] == '+') ? +1 : -1;
  Settings next = settings;
  double v[1];

  if (kind == 'i') {
    if (step) {
      int idx = constrain(inputGainIndex(next.in_vol) + dir, 0, 8);
      next.in_vol = inputVolLevels[idx];
    } else if (parseNumbers(arg, v, 1) == 1 && v[0] >= 0 && v[0] <= 8 && v[0] == floor(v[0])) {
      next.in_vol = inputVolLevels[(int)v[0]];
    } else { replyLine(output, LOG_LEVEL_ERROR, "Usage: Gi<0-8>, Gi+, Gi-"); return; }
  } else if (kind == 'o') {
    if (step) {
      next.out_vol = (int)clampf((float)(next.out_vol + dir * AUDIO_OUTPUT_VOLUME_STEP), 0.0f, 100.0f);
    } else if (parseNumbers(arg, v, 1) == 1 && v[0] >= 0 && v[0] <= 100 && v[0] == floor(v[0])) {
      next.out_vol = (int)v[0];
    } else { replyLine(output, LOG_LEVEL_ERROR, "Usage: Go<0-100>, Go+, Go-"); return; }
  } else if (kind == 's') {
    if (step) {
      next.sw_gain = clampf(dir > 0 ? next.sw_gain * SW_GAIN_STEP_FACTOR : next.sw_gain / SW_GAIN_STEP_FACTOR, SW_GAIN_MIN, SW_GAIN_MAX);
    } else if (parseNumbers(arg, v, 1) == 1) {
      next.sw_gain = (float)v[0];
    } else { replyLine(output, LOG_LEVEL_ERROR, "Usage: Gs<%.1f-%.1f>, Gs+, Gs-", SW_GAIN_MIN, SW_GAIN_MAX); return; }
  } else {
    replyLine(output, LOG_LEVEL_ERROR, "Usage: Gi (HW input gain), Go (HW output gain), Gs (software gain)");
    return;
  }
  if (!commitSettings(output, next)) return;
  if (kind == 's') replyLine(output, LOG_LEVEL_INFO, "Software gain = %.2f", settings.sw_gain);
  else             printCodecVolumeStatus(output, LOG_LEVEL_INFO, settings);
}

// N<0|1|2> subtraction mode, Ng<x> gain on the subtracted (left, background) channel, Nb<x> bias in counts
void handleSubtractCommand(const char *cmd, Print &output) {
  Settings next = settings;
  double v[1];
  if (cmd[1] == 'g') {
    if (parseNumbers(cmd + 2, v, 1) != 1) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Ng<%.1f-%.1f>", NOISE_LEFT_SCALE_MIN, NOISE_LEFT_SCALE_MAX); return; }
    next.nc_gain = (float)v[0];
  } else if (cmd[1] == 'b') {
    if (parseNumbers(cmd + 2, v, 1) != 1) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Nb<%.0f..%.0f> counts", -NC_BIAS_MAX, NC_BIAS_MAX); return; }
    next.nc_bias = (float)v[0];
  } else if (parseNumbers(cmd + 1, v, 1) == 1 && (v[0] == 0 || v[0] == 1 || v[0] == 2)) {
    next.nc_mode = (uint8_t)v[0];
  } else { replyLine(output, LOG_LEVEL_ERROR, "Usage: N0 off, N1 result in both ears, N2 left original and right result; Ng<x> gain; Nb<x> bias"); return; }
  if (commitSettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "Subtraction R-L = %s, left gain %.2f, bias %.0f",
                                  settings.nc_mode == 0 ? "OFF" : settings.nc_mode == 1 ? "ON, result in both ears" : "ON, left original and right result",
                                  settings.nc_gain, settings.nc_bias);
}

// Shared link commands and Stethoscope audio and pressure reporting controls.
void handleLinkCommand(const char *cmd, CommandReply &output, CommandSource source) {
  Settings next = settings;
  double v[1];
  if (strcmp(cmd, "Li") == 0 || strcmp(cmd, "LI") == 0) {
    next.fast_i2c = cmd[1] == 'I';
    const uint32_t clockHz = i2cClockHz(next);
    if (!setSharedI2cClock(clockHz)) {
      replyLine(output, LOG_LEVEL_ERROR, "I2C clock change failed. Send i for status or Lir to restart the bus.");
      return;
    }
    publishSettings(next);
    replyLine(output, LOG_LEVEL_INFO, "I2C clock set to %lu kHz. Save with Ps.", (unsigned long)(clockHz / 1000));
  } else if (strcmp(cmd, "Lir") == 0) {
    const bool restarted = restartSharedI2c(false);
    const bool verified = restarted && verifySharedI2c();
    printI2cRecovery(output, !restarted ? LOG_LEVEL_ERROR : verified ? LOG_LEVEL_INFO : LOG_LEVEL_WARN);
  } else if (strcmp(cmd, "Lss") == 0 || strcmp(cmd, "Lbs") == 0) {
    const bool usb = cmd[1] == 's';
    auto &queue = usb ? usb_out_buff : ble_out_buff;
    replyLine(output, REPLY_QUERY, "%s telemetry %s, queue %u/%u bytes, %lu lines dropped, %lu bytes accepted",
          usb ? "USB" : "BLE", data_reporting && (settings.data_out & (usb ? DATA_OUT_USB : DATA_OUT_BLE)) ? "on" : "off",
          (unsigned)queue.available(), (unsigned)queue.capacity(),
          (unsigned long)(usb ? usb_lines_dropped : ble_lines_dropped),
          (unsigned long)(usb ? usb_bytes_sent : ble_bytes_sent));
    if (usb) {
      replyLine(output, REPLY_QUERY, "  USB link %s, transport %s, %lu queue resets since boot",
                usbLinkPresent ? "present" : "absent", usbHostPolling ? "ready" : "waiting",
                (unsigned long)usbQueueResets);
    } else {
      replyLine(output, REPLY_QUERY, "BLE %s, %lu stall disconnects",
            bleShutdownIncomplete ? "shutdown incomplete" : !ble_on ? "stopped" : blePeerClosing ? "closing peer" :
            ble_subscribed ? "subscribed" : ble.isConnected() ? "connected" : "advertising",
            (unsigned long)ble_stall_disconnects);
      if (bleLastRecoveryError) replyLine(output, REPLY_QUERY, "BLE last recovery error: %s", bleLastRecoveryError);
      if (ble_on) output.printBleStats(ble);
    }
  } else if (strcmp(cmd, "Lsr") == 0 || strcmp(cmd, "Lbr") == 0) {
    const bool usb = cmd[1] == 's';
    const float factor = usb ? settings.usb_decim : settings.ble_decim;
    const float audioRate = (appMode == APP_MODE_STETHOSCOPE || appMode == APP_MODE_BOTH) ?
        settings.fs_khz * 1000.0f / factor : 0.0f;
    const float pressureCandidateRate = (float)settings.p_rate / settings.p_decim;
    const float audioBlockRate = HW_KHZ(settings.fs_khz) * 1000.0f / AUDIO_BLOCK_FRAMES;
    const float pressureRate = appMode == APP_MODE_BOTH ? fminf(pressureCandidateRate, fminf(audioRate, audioBlockRate)) :
        appMode == APP_MODE_PRESSURE ? pressureCandidateRate / factor : 0.0f;
    replyLine(output, REPLY_QUERY, "%s nominal with telemetry and acquisition on: %.2f audio rows/s, %.2f pressure values/s",
          usb ? "USB" : "BLE", audioRate, pressureRate);
  } else if (strncmp(cmd, "Lsa", 3) == 0 || strncmp(cmd, "Lba", 3) == 0) {
    const bool usb = cmd[1] == 's';
    auto &factor = usb ? next.usb_decim : next.ble_decim;
    if (!cmd[3]) {
      replyLine(output, REPLY_QUERY, "%s%u", usb ? "Lsa" : "Lba", factor);
      return;
    }
    if (parseNumbers(cmd + 3, v, 1) != 1 || v[0] < 1 || v[0] > AUDIO_DECIMATION_MAX || v[0] != floor(v[0])) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Lsa<1..255> or Lba<1..255>"); return;
    }
    factor = static_cast<uint16_t>(v[0]);
    publishSettings(next);
    replyLine(output, LOG_LEVEL_INFO, "%s%u, save with Ps", usb ? "Lsa" : "Lba", factor);
  } else if (strncmp(cmd, "Lsu", 3) == 0 || strncmp(cmd, "Lbu", 3) == 0) {
    const bool usb = cmd[1] == 's';
    auto &estimate = usb ? next.usb_payload_bps : next.ble_payload_bps;
    if (!cmd[3]) {
      replyLine(output, REPLY_QUERY, "%s%lu estimated payload bytes/s", usb ? "Lsu" : "Lbu", (unsigned long)estimate);
      return;
    }
    if (parseNumbers(cmd + 3, v, 1) != 1 || v[0] < MIN_PAYLOAD_BPS || v[0] > MAX_PAYLOAD_BPS || v[0] != floor(v[0])) {
      replyLine(output, LOG_LEVEL_ERROR, "Use Lsu or Lbu with 500..4000000 bytes/s"); return;
    }
    estimate = static_cast<uint32_t>(v[0]);
    publishSettings(next);
    replyLine(output, LOG_LEVEL_INFO, "%s%lu, save with Ps", usb ? "Lsu" : "Lbu", (unsigned long)estimate);
  } else if (cmd[1] == 'H' || strcmp(cmd, "Lh") == 0) {
    if (cmd[2]) {
      if (parseNumbers(cmd + 2, v, 1) != 1 || v[0] < 1 || v[0] > AUDIO_DECIMATION_MAX || v[0] != floor(v[0])) {
        replyLine(output, LOG_LEVEL_ERROR, "Use LH or LH<1..255> for playback sample and hold, or Lh for full-rate playback"); return;
      }
      next.playback_decim = static_cast<uint16_t>(v[0]);
    }
    next.aud_dec = cmd[1] == 'H';
    publishSettings(next);
    if (settings.aud_dec) replyLine(output, LOG_LEVEL_INFO, "Playback LH%u: sample and hold at %.0f Hz, save with Ps", settings.playback_decim,
                              settings.fs_khz * 1000.0f / settings.playback_decim);
    else replyLine(output, LOG_LEVEL_INFO, "Playback Lh: full rate, save with Ps");
  } else if (cmd[1] == 's') {
    if (parseNumbers(cmd + 2, v, 1) != 1 || v[0] < 9600 || v[0] > 2000000 || v[0] != floor(v[0])) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Ls<baud>, 9600..2000000"); return; }
    settings.serial_baud = (uint32_t)v[0];
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    replyLine(output, LOG_LEVEL_INFO, "Serial baud rate %lu stored, but native USB has no baud rate, it only matters on boards with a UART bridge", (unsigned long)settings.serial_baud);
#else
    replyLine(output, LOG_LEVEL_INFO, "Serial baud rate %lu, save with Ps and reboot with x to apply, then reconnect the terminal at the new rate", (unsigned long)settings.serial_baud);
#endif
  } else if ((cmd[1] == 'b' || cmd[1] == 'B') && cmd[2] == '\0') {   // Lb: BLE off, LB: BLE on
    settings.ble_en = (cmd[1] == 'B');
    if (settings.ble_en) {
      bleStart();
      if (ble_on) replyLine(output, LOG_LEVEL_INFO, "BLE started as '%s', save with Ps to start it at boot", settings.ble_name);
      else replyLine(output, LOG_LEVEL_ERROR, "BLE start failed");
    } else {
      replyLine(output, LOG_LEVEL_INFO, "BLE stopped, save with Ps to keep it off after a reboot");   // before the stop: this may be the reply to a BLE command
      scheduleReplyAction(ReplyAction::StopBle, source);
    }
  } else if (cmd[1] == 'p') {   // Lp: pressure output decimation
    if (parseNumbers(cmd + 2, v, 1) != 1 || v[0] < 1 || v[0] > P_DECIM_MAX || v[0] != floor(v[0])) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Lp<1-%d>", P_DECIM_MAX); return; }
    next.p_decim = (uint16_t)v[0];
    if (commitSettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "Pressure output every %u-th reading, %.1f values per second", settings.p_decim, (float)settings.p_rate / settings.p_decim);
  } else if (strncmp(cmd, "Lbm", 3) == 0) {
    if (parseNumbers(cmd + 3, v, 1) != 1 || v[0] < 0 || v[0] > 3 || v[0] != floor(v[0])) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Lbm0 Fast, Lbm1 LowPower, Lbm2 LongRange, Lbm3 Balanced"); return; }
    settings.ble_mode = (uint8_t)v[0];
    const bool restart = ble_on && static_cast<uint8_t>(ble.getMode()) != settings.ble_mode;
    replyLine(output, LOG_LEVEL_INFO, "BLE mode = %s, %s", bleModeName(settings.ble_mode), restart ? "BLE restarts" : "save with Ps");
    if (restart) scheduleReplyAction(ReplyAction::RestartBle, source);
  } else if (strncmp(cmd, "Lbp", 3) == 0) {
    const bool autoPwr = strcmp(cmd, "Lbpd") == 0;
    if (!autoPwr && (parseNumbers(cmd + 3, v, 1) != 1 || v[0] < BLE_PWR_MIN || v[0] > BLE_PWR_MAX || v[0] != floor(v[0]))) {
      replyLine(output, LOG_LEVEL_ERROR, "Usage: Lbp<%d..%d dBm>, Lbpd = default of the BLE mode", BLE_PWR_MIN, BLE_PWR_MAX); return;
    }
    settings.ble_pwr = autoPwr ? (int8_t)BLE_PWR_AUTO : (int8_t)v[0];
    if (autoPwr) replyLine(output, LOG_LEVEL_INFO, "BLE power = default of the mode, %s", ble_on ? "BLE restarts" : "save with Ps");
    else         replyLine(output, LOG_LEVEL_INFO, "BLE power = %d dBm, %s", settings.ble_pwr, ble_on ? "applied now" : "save with Ps");
    if (ble_on && autoPwr) scheduleReplyAction(ReplyAction::RestartBle, source);
    else if (ble_on && NimBLEDevice::setPower(settings.ble_pwr, PWR_ALL)) activeBlePower = settings.ble_pwr;
  } else if (strncmp(cmd, "Lbn", 3) == 0) {
    const char *name = cmd + 3;
    while (*name == ' ') name++;
    if (!setBleName(settings, name, output)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Lbn<name>, 1..%u printable ASCII characters", (unsigned)BLE_NAME_MAX); return; }
    replyLine(output, LOG_LEVEL_INFO, "BLE name '%s', save with Ps; Lb then LB applies it now", settings.ble_name);
  } else {
    replyLine(output, LOG_LEVEL_ERROR, "Unknown link command '%s', send ? for link and audio reporting commands", cmd);
  }
}

// Q: pressure. QF/Qf low-pass (like FL/Fl), Qc<x> calibration factor, Qz zero now (cuff open to air)
// Upper case QF: on, lower case Qf: off. No number: switch. Number: QF<Hz> sets the cutoff and switches on, Qf<Hz> sets the cutoff only.
void handlePressureCommand(const char *cmd, Print &output) {
  Settings next = settings;
  double v[1];
  if (strcmp(cmd, "Qs") == 0) {
    replyLine(output, REPLY_QUERY, "Pressure %s, Qr%u, Lp%u, Qc%.4f, low-pass %s at %.2f Hz, zero %s",
          pressureRunning ? "running" : pressureInitialized ? "stopped" : "unavailable",
          settings.p_rate, settings.p_decim, settings.p_cal, settings.p_lp_en ? "on" : "off",
          settings.p_lp_fc, pressureZeroOk ? "measured" : "unverified");
    return;
  } else if (cmd[1] == 'z' && cmd[2] == '\0') {
    if (!pressureInitialized) { replyLine(output, LOG_LEVEL_ERROR, "Pressure sensor not started, use m1 or m3"); return; }
    replyLine(output, REPLY_QUERY, "Zeroing, keep the cuff open to air");
    oledMessage("Zeroing...", "Open cuff to air");
    measurePressureZero(output);                         // takes half a second, reports the result, restarts the low-pass
    updateOLED = true;
    return;
  } else if (cmd[1] == 'F' || cmd[1] == 'f') {
    if (cmd[2] == '\0') {
      next.p_lp_en = (cmd[1] == 'F');
    } else {
      if (parseNumbers(cmd + 2, v, 1) != 1) { replyLine(output, LOG_LEVEL_ERROR, "Usage: QF[Hz] low-pass on, Qf low-pass off, Qf<%.1f-%.1f Hz> cutoff only (maximum is 0.4 x Qr)", P_LP_FC_MIN, P_LP_FC_MAX(settings.p_rate)); return; }
      next.p_lp_fc = (float)v[0];
      if (cmd[1] == 'F') next.p_lp_en = true;
    }
  } else if (cmd[1] == 'r') {   // Qr<n>: readings per second, the low-pass cutoff is moved into the range of the new rate
    if (parseNumbers(cmd + 2, v, 1) != 1 || v[0] < P_RATE_MIN || v[0] > P_RATE_MAX || v[0] != floor(v[0])) {
      replyLine(output, LOG_LEVEL_ERROR, "Usage: Qr<%d-%d> readings per second, recommended %d-%d", P_RATE_MIN, P_RATE_MAX, P_RATE_REC_MIN, P_RATE_REC_MAX); return;
    }
    next.p_rate = (uint8_t)v[0];
    const float fcMax = P_LP_FC_MAX(next.p_rate);
    if (next.p_lp_fc > fcMax) {
      replyLine(output, LOG_LEVEL_WARN, "Warning: the pressure low-pass cutoff %.1f Hz is above 0.4 x the new rate (%.1f Hz), it is set to %.1f Hz", next.p_lp_fc, fcMax, fcMax);
      next.p_lp_fc = fcMax;
    }
    if (commitSettings(output, next)) {
      replyLine(output, LOG_LEVEL_INFO, "Pressure rate = %u readings per second (%.1f ms apart), low-pass range 0.1 to %.1f Hz, output %.2f values per second (Lp%u), save with Ps",
            settings.p_rate, 1000.0f / settings.p_rate, fcMax, (float)settings.p_rate / settings.p_decim, settings.p_decim);
      if (settings.p_rate < P_RATE_REC_MIN || settings.p_rate > P_RATE_REC_MAX)
        replyLine(output, LOG_LEVEL_WARN, "Warning: outside the recommended %d to %d per second", P_RATE_REC_MIN, P_RATE_REC_MAX);
    }
    return;
  } else if (cmd[1] == 'c') {
    if (parseNumbers(cmd + 2, v, 1) != 1) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Qc<%.1f-%.1f>, mmHg = (reading - zero) / Qc", P_CAL_MIN, P_CAL_MAX); return; }
    next.p_cal = (float)v[0];
  } else { replyLine(output, LOG_LEVEL_ERROR, "Usage: QF/Qf[Hz] low-pass on/off, Qr<n> readings per second, Qc<x> calibration factor, Qz zero now"); return; }
  if (commitSettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "Pressure low-pass %s @ %.1f Hz, calibration factor %.4f, save with Ps", settings.p_lp_en ? "ON" : "OFF", settings.p_lp_fc, settings.p_cal);
}

// a<0-3> input source, o<1|2> output line, Tl / Tr / Tn simulated tones and noise
void handleRoutingCommand(const char *cmd, Print &output) {
  Settings next = settings;
  double v[2];
  if (cmd[0] == 'a') {
    if (parseNumbers(cmd + 1, v, 1) != 1 || v[0] < IN_SRC_LINE1 || v[0] > IN_SRC_TONES_NOISE || v[0] != floor(v[0])) { replyLine(output, LOG_LEVEL_ERROR, "Usage: a1 Line 1, a2 Line 2, a3 simulated tones, a4 simulated tones + noise"); return; }
    next.in_src = (uint8_t)v[0];
    if (commitSettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "Input source = %s", settings.in_src == IN_SRC_LINE1 ? "Line 1" : settings.in_src == IN_SRC_LINE2 ? "Line 2" :
                                                      settings.in_src == IN_SRC_TONES ? "simulated tones" : "simulated tones + white noise");
  } else if (cmd[0] == 'o') {
    if (parseNumbers(cmd + 1, v, 1) != 1 || (v[0] != 1 && v[0] != 2)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: o1 Line 1 (line out), o2 Line 2 (headphone)"); return; }
    next.out_line = (uint8_t)v[0];
    if (commitSettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "Output line = Line %u", settings.out_line);
  } else if (cmd[1] == 'n') {   // Tn<amp>
    if (parseNumbers(cmd + 2, v, 1) != 1 || v[0] < 0 || v[0] > SIM_AMP_MAX || v[0] != floor(v[0])) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Tn<0-%d> peak counts", SIM_AMP_MAX); return; }
    next.noise_amp = (uint16_t)v[0];
    if (commitSettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "Simulated noise amplitude = %u", settings.noise_amp);
  } else if (cmd[1] == 'l' || cmd[1] == 'r') {   // Tl / Tr <Hz>[,<amp>]
    const int n = parseNumbers(cmd + 2, v, 2);
    const float toneMax = SIM_TONE_HZ_MAX;
    if (n < 1 || v[0] < SIM_TONE_HZ_MIN || v[0] > toneMax || (n == 2 && (v[1] < 0 || v[1] > SIM_AMP_MAX || v[1] != floor(v[1])))) {
      replyLine(output, LOG_LEVEL_ERROR, "Usage: Tl or Tr <%.0f-%.0f Hz>[,<0-%d peak counts>]", SIM_TONE_HZ_MIN, toneMax, SIM_AMP_MAX); return;
    }
    if (cmd[1] == 'l') { next.tone_l_hz = (float)v[0]; if (n == 2) next.tone_l_amp = (uint16_t)lrint(v[1]); }
    else               { next.tone_r_hz = (float)v[0]; if (n == 2) next.tone_r_amp = (uint16_t)lrint(v[1]); }
    if (commitSettings(output, next)) {
      replyLine(output, LOG_LEVEL_INFO, "Simulated tones: left %.1f Hz amp %u, right %.1f Hz amp %u", settings.tone_l_hz, settings.tone_l_amp, settings.tone_r_hz, settings.tone_r_amp);
      const float aliasHz = SIM_TONE_ALIAS_HZ(settings.fs_khz * 1000.0f);
      if (settings.tone_l_hz > aliasHz || settings.tone_r_hz > aliasHz)
        replyLine(output, LOG_LEVEL_WARN, "Warning: a tone is above 0.45 x the sample rate (%.0f Hz), it will alias (Aa) or be removed (AA)", aliasHz);
    }
  } else {
    replyLine(output, LOG_LEVEL_ERROR, "Usage: Tl<Hz>[,<amp>], Tr<Hz>[,<amp>], Tn<amp>");
  }
}

// P: persistence
void handlePersistenceCommand(const char *cmd, Print &output, CommandSource source) {
  if (cmd[2] != '\0' && !(cmd[1] == 'r' && cmd[2] >= '1' && cmd[2] <= '4' && cmd[3] == '\0')) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Ps (save), Pl (load), Pd (print saved), Pc (clear saved), Pr or Pr1 (default configuration), Pr2 Pr3 Pr4 (other configurations)"); return; }
  switch (cmd[1]) {
    case 's':
      if (saveSettings(settings)) replyLine(output, LOG_LEVEL_INFO, "Settings saved");
      else replyLine(output, LOG_LEVEL_ERROR, "Saving settings failed");
      break;
    case 'l': {
      Settings next{};
      const ProfileRead result = readSettings(next, output);
      if (result != ProfileRead::Loaded) {
        replyLine(output, LOG_LEVEL_ERROR, "%s", result == ProfileRead::Missing ? "No saved settings" :
                  "Saved profile is invalid or unsupported");
        break;
      }
      const bool run = measurement_running && next.mode != APP_MODE_OFF;
      applyProfileDevices(next, run, false);
      applyLogLevel(settings.log_level);
      if (profileClock.failure || profilePressure.failure || profileAudio.failure || profileOled.failure)
        replyLine(output, LOG_LEVEL_WARN, "Profile applied with device fallbacks. Send i for results.");
      else
        replyLine(output, LOG_LEVEL_INFO, "Settings loaded");
      if (profileChangesRadio() || bleShutdownIncomplete) {
        replyLine(output, LOG_LEVEL_INFO, "Applying saved BLE settings after this reply");
        scheduleReplyAction(ReplyAction::ApplyProfileRadio, source);
      } else {
        profileRadio = {};
      }
      if (logGetLevel() <= LOG_LEVEL_INFO) printSettings(output, LOG_LEVEL_INFO, settings);
      break;
    }
    case 'd': {
      Settings saved{};
      const ProfileRead result = readSettings(saved, output);
      if (result != ProfileRead::Loaded) {
        replyLine(output, REPLY_QUERY, "%s", result == ProfileRead::Missing ? "No saved settings" :
                  "Saved profile is invalid or unsupported");
        break;
      }
      replyLine(output, REPLY_QUERY, "Saved settings:");
      printSettings(output, REPLY_QUERY, saved);
      break;
    }
    case 'c':
      if (clearSettings()) replyLine(output, LOG_LEVEL_INFO, "Saved settings cleared");
      else replyLine(output, LOG_LEVEL_ERROR, "Clearing settings failed");
      break;
    case 'r': {   // Pr or Pr1: the default configuration, Pr2, Pr3, Pr4: the configurations of Stethoscope_Firmware.md
      // The settings, the mode, the BLE radio and the data output all follow the configuration. Nothing of what was
      // there before is kept, except the log level. The pressure zero is not repeated (send Qz with the cuff open to air).
      static const char *const cfgName[4] = {"Default", "Stethoscope and blood pressure", "Listen to microphone", "Tone simulation"};
      const int cfg = (cmd[2] == '\0') ? 1 : cmd[2] - '0';
      Settings d; setDefaults(d);                  // configuration 1 is the default settings
      d.log_level = settings.log_level;            // keep the current log level and link identity until reboot
      if (cfg == 2) {                              // chest piece and background microphone, band-pass, subtraction, pressure, BLE Fast and USB
        d.fs_khz = 4;  d.in_vol = inputVolLevels[4];
        d.hp_en = true; d.lp_en = true; d.lp_fc = 1000.0f;
        d.nc_mode = 1;
        d.playback_decim = d.usb_decim = d.ble_decim = 2;
        d.p_rate = 50; d.p_lp_en = true; d.p_lp_fc = 5.0f; d.p_decim = 4;
        d.ble_en = true; d.ble_mode = 0; d.ble_pwr = 0; d.data_out = DATA_OUT_ALL;
      } else if (cfg == 3) {                       // jack microphone to the headphones, 32 kHz, no filters
        d.fs_khz = 32; d.in_src = IN_SRC_LINE2;
        d.nc_mode = 1; d.nc_gain = 0.0f;
        d.playback_decim = d.usb_decim = d.ble_decim = 2;
        d.mode = APP_MODE_STETHOSCOPE;
      } else if (cfg == 4) {                       // simulated tones and noise, 8 kHz, alias filter off
        d.fs_khz = 8;  d.aa_en = false; d.in_src = IN_SRC_TONES_NOISE;
        d.tone_l_hz = 1300.0f; d.tone_l_amp = 16000;
        d.tone_r_hz = 700.0f;  d.tone_r_amp = 16000;
        d.noise_amp = 8000;
        d.playback_decim = d.usb_decim = d.ble_decim = 1;
        d.mode = APP_MODE_STETHOSCOPE;
      }
      if (commitModeSettings(output, d, d.mode != APP_MODE_OFF)) {
        applyLogLevel(settings.log_level);
        data_reporting = (cfg != 1);               // the default configuration has the data stream off
        replyLine(output, LOG_LEVEL_INFO, "Configuration %d (%s) active, save with Ps", cfg, cfgName[cfg - 1]);
        if (logGetLevel() <= LOG_LEVEL_INFO) printSettings(output, LOG_LEVEL_INFO, settings);                   // before BLE restarts: this may be the reply to a BLE command
        if (ble_on || settings.ble_en) scheduleReplyAction(ReplyAction::RestartBle, source);
      }
      break;
    }
    default:
      replyLine(output, LOG_LEVEL_ERROR, "Usage: Ps (save), Pl (load), Pd (print saved), Pc (clear saved), Pr or Pr1 (default configuration), Pr2 Pr3 Pr4 (other configurations)");
      break;
  }
}

void handleParameterCommand(const char *cmd, CommandReply &output, CommandSource source) {
  double v[1];
  switch (cmd[0]) {
    case 'm':
      if (parseNumbers(cmd + 1, v, 1) != 1 || (v[0] != 0 && v[0] != 1 && v[0] != 2 && v[0] != 3)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: m0 off, m1 pressure, m2 audio, m3 both"); return; }
      {
        Settings next = settings;
        next.mode = static_cast<uint8_t>(v[0]);   // a mode change starts measuring, m0 stops
        if (commitModeSettings(output, next, next.mode != APP_MODE_OFF))
          replyLine(output, LOG_LEVEL_INFO, "Mode active: %s", modeName(appMode));
      }
      break;
    case 'A':
      if (cmd[1] == 'A' || cmd[1] == 'a') {   // AA alias filter on, Aa off
        if (cmd[2] != '\0') { replyLine(output, LOG_LEVEL_ERROR, "Usage: AA alias filter on, Aa off"); return; }
        Settings next = settings;
        next.aa_en = (cmd[1] == 'A');
        if (commitSettings(output, next)) {
          replyLine(output, LOG_LEVEL_INFO, "Alias filter %s (4th order low-pass at 0.4 x sample rate, for simulated input and when R1, R2, R4 drop frames), save with Ps", settings.aa_en ? "ON" : "OFF");
          if (!settings.aa_en && settings.in_src < IN_SRC_TONES && settings.fs_khz >= 8)
            replyLine(output, LOG_LEVEL_WARN, "Warning: for the audio input at 8 kHz and higher the alias filter of the codec can not be turned off, aliasing above half the sample rate is not possible. Use playback sample and hold (for example R16 with LH2), or R1, R2, R4 to see aliasing.");
        }
        break;
      }
      if (parseNumbers(cmd + 1, v, 1) != 1 || (v[0] != 0 && v[0] != 1)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: A0 or A1, start measuring at boot off/on"); return; }
      settings.autostart = (v[0] == 1);
      replyLine(output, LOG_LEVEL_INFO, "Autostart = %s, save with Ps", settings.autostart ? "ON" : "OFF");
      break;
    case 'z': {   // data output links: lower case switches a link off, upper case switches it on and starts the data output
      uint8_t mask = settings.data_out;
      bool report = data_reporting;
      if (cmd[2] != '\0') { replyLine(output, LOG_LEVEL_ERROR, "Data reporting commands must be exactly two characters"); return; }
      switch (cmd[1]) {
        case 's': mask &= (uint8_t)~DATA_OUT_USB; break;
        case 'b': mask &= (uint8_t)~DATA_OUT_BLE; break;
        case 'a': mask = 0; break;
        case 'S': mask |= DATA_OUT_USB; report = true; break;
        case 'B': mask |= DATA_OUT_BLE; report = true; break;
        case 'A': mask = DATA_OUT_ALL;  report = true; break;
        default:  replyLine(output, LOG_LEVEL_ERROR, "Unknown data reporting command, z[s|b|a] switch off, z[S|B|A] switch on USB, BLE, all"); return;
      }
      if (mask == 0) report = false;
      settings.data_out = mask;
      data_reporting = report;
      replyLine(output, LOG_LEVEL_INFO, "Data reporting: %s, USB %s, BLE %s", data_reporting ? "ON" : "OFF",
            (mask & DATA_OUT_USB) ? "on" : "off", (mask & DATA_OUT_BLE) ? "on" : "off");
      break;
    }
    case 'R': {   // sample rate in kHz; cutoffs are moved into the range of the new rate (tones keep their frequency)
      if (parseNumbers(cmd + 1, v, 1) != 1 || (v[0] != 1 && v[0] != 2 && v[0] != 4 && v[0] != 8 && v[0] != 16 && v[0] != 32 && v[0] != 48)) { replyLine(output, LOG_LEVEL_ERROR, "Usage: R1, R2, R4, R8, R16, R32 or R48 (sample rate in kHz)"); return; }
      Settings next = settings;
      next.fs_khz = (uint8_t)v[0];
      const float fs = next.fs_khz * 1000.0f;
      next.hp_fc     = clampf(next.hp_fc,     HP_CUTOFF_MIN_HZ,    HP_CUTOFF_MAX_HZ(fs));
      next.lp_fc     = clampf(next.lp_fc,     LP_CUTOFF_MIN_HZ(fs), LP_CUTOFF_MAX_HZ(fs));
      if (commitSettings(output, next)) {
        replyLine(output, LOG_LEVEL_INFO, "Sample rate = %u kHz (codec %u kHz, keeps every %u-th frame): high-pass %.1f Hz, low-pass %.1f Hz, audio rows/s USB %.0f and BLE %.0f, save with Ps",
              settings.fs_khz, HW_KHZ(settings.fs_khz), HW_KHZ(settings.fs_khz) / settings.fs_khz, settings.hp_fc, settings.lp_fc,
              fs / settings.usb_decim, fs / settings.ble_decim);
        if (settings.tone_l_hz > SIM_TONE_ALIAS_HZ(fs) || settings.tone_r_hz > SIM_TONE_ALIAS_HZ(fs))
          replyLine(output, LOG_LEVEL_WARN, "Warning: a tone is above 0.45 x the sample rate (%.0f Hz), it will alias (Aa) or be removed (AA)", SIM_TONE_ALIAS_HZ(fs));
      }
      break;
    }
    case 'F': handleFilterCommand(cmd, output);      break;
    case 'G': handleGainCommand(cmd, output);        break;
    case 'N': handleSubtractCommand(cmd, output);    break;
    case 'B': {   // Bq<1-16>: quantizer bits, 16 = off
      if (cmd[1] != 'q' || parseNumbers(cmd + 2, v, 1) != 1 || v[0] < 1 || v[0] > 16 || v[0] != floor(v[0])) { replyLine(output, LOG_LEVEL_ERROR, "Usage: Bq<1-16> quantizer bits, Bq16 = off"); return; }
      Settings next = settings;
      next.q_bits = (uint8_t)v[0];
      if (commitSettings(output, next)) {
        if (settings.q_bits == 16) replyLine(output, LOG_LEVEL_INFO, "Quantizer OFF (16 bit), save with Ps");
        else replyLine(output, LOG_LEVEL_INFO, "Quantizer %u bit, step %u counts, %u levels, save with Ps", settings.q_bits, 1U << (16 - settings.q_bits), 1U << settings.q_bits);
      }
      break;
    }
    case 'a':
    case 'o':
    case 'T': handleRoutingCommand(cmd, output);     break;
    case 'Q': handlePressureCommand(cmd, output);    break;
    case 'L': handleLinkCommand(cmd, output, source); break;
    case 'O': {
      if (strcmp(cmd, "Oc") == 0) {
        replyLine(output, REPLY_QUERY, "OLED contrast Oc%u (%s)", settings.oled_contrast,
                  oledReady && oledEnabled ? "applied" : "at next OLED power-on");
        break;
      }
      if (cmd[1] != 'c' || parseNumbers(cmd + 2, v, 1) != 1 || v[0] < 0 || v[0] > 255 || v[0] != floor(v[0])) {
        replyLine(output, LOG_LEVEL_ERROR, "Usage: O / o: OLED on / off, Oc<0-255>: contrast");
        return;
      }
      Settings next = settings;
      next.oled_contrast = (uint8_t)v[0];
      if (commitSettings(output, next)) replyLine(output, LOG_LEVEL_INFO, "OLED contrast Oc%u, save with Ps", settings.oled_contrast);
      break;
    }
    case 'P': handlePersistenceCommand(cmd, output, source); break;
    case 'l': {
      if (parseNumbers(cmd + 1, v, 1) != 1 || v[0] < LOG_LEVEL_DEBUG || v[0] > LOG_LEVEL_NONE || v[0] != floor(v[0])) {
        replyLine(output, LOG_LEVEL_ERROR, "Usage: l<0-5>  0 debug, 1 info, 2 warning, 3 error, 4 critical, 5 none"); return;
      }
      settings.log_level = (uint8_t)v[0];
      applyLogLevel(settings.log_level);
      replyLine(output, LOG_LEVEL_INFO, "Log level %u", settings.log_level);
      break;
    }
    default:
      replyLine(output, LOG_LEVEL_ERROR, "Unknown command '%s', ? for help", cmd);
      break;
  }
}

void serviceCommands(Stream &stream, LineReader<128> &reader, char *input,
                     OutputQueue &queue, CommandSource source) {
  if (replyAction != ReplyAction::None || queue.capacity() - queue.available() < REPLY_BYTES) return;
  const auto result = reader.pollResult(stream, input, 128, COMMAND_BYTES_PER_PASS);
  const bool fromBle = source == CommandSource::Ble;
  if (result == LineReader<128>::Result::Pending ||
      (fromBle && !bleSessionReady())) return;
  commandReply.clear();
  if (result == LineReader<128>::Result::Rejected) {
    replyLine(commandReply, LOG_LEVEL_ERROR, "Invalid or oversized command. Send ? for help.");
  } else {
    while (*input == ' ' || *input == '\t') ++input;
    size_t length = strlen(input);
    while (length && (input[length - 1] == ' ' || input[length - 1] == '\t')) input[--length] = '\0';
    if (!length) return;
    if (length == 1) handleGeneralCommand(input[0], commandReply, source);
    else handleParameterCommand(input, commandReply, source);
    refreshTelemetryStreams();
  }
  if (!fromBle || bleSessionReady()) {
    commandReply.enqueue(queue);
  }
}

// Boot helper
// A bench build can pause briefly for the serial monitor before initialization.
void serialTrigger(uint32_t timeout) {
  if (timeout == 0) return;
  LOGI("Press Enter to continue or wait %lu ms.", static_cast<unsigned long>(timeout));
  const uint32_t startTime = millis();
  while (!Serial.available() && millis() - startTime < timeout) {
    firmwareDiagnostics.drain();
    drainUsb();
    delay(10);
  }
  while (Serial.available()) { Serial.read(); }
}

// ===================== SETUP =====================

// Serial.setTxBufferSize() exists for UART and hardware CDC, not for TinyUSB CDC (ESP32-S3 with USB mode TinyUSB)
#if !(defined(CONFIG_IDF_TARGET_ESP32S3) && defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 0) && ARDUINO_USB_CDC_ON_BOOT)
  #define SERIAL_HAS_TX_BUFFER_SIZE 1
#endif

void setup() {
#ifdef SERIAL_HAS_TX_BUFFER_SIZE
  Serial.setTxBufferSize(4096);   // must be before begin(), more room for the data between two passes of the main loop
#endif
  Serial.begin(BAUDRATE);
  logSetOutput(firmwareDiagnostics);
#if AUDIO_DRIVER_LOGGIN_ACTVIE && !defined(AUDIO_DRIVER_LOGGING_IDF)
  // The sketch reports codec errors with the shared logger and USB queue.
  audio_driver::AudioDriverLogger.end();
#endif
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  Serial.setTimeout(1000);      // default is 1000
  // Settings -------------------
  setDefaults(settings);
  const ProfileRead savedProfile = readSettings(settings, firmwareDiagnostics);
  bootLoadedProfile = savedProfile == ProfileRead::Loaded;
  applyLogLevel(settings.log_level);
#if !defined(ARDUINO_USB_CDC_ON_BOOT) || !ARDUINO_USB_CDC_ON_BOOT   // native USB CDC has no baud rate
  if (settings.serial_baud != BAUDRATE) Serial.updateBaudRate(settings.serial_baud);
#endif
  printWakeReason();
  if (bootLoadedProfile) LOGI("Loaded saved settings");
  else if (savedProfile == ProfileRead::Invalid) LOGW("Saved profile is invalid or unsupported; using defaults");
  else LOGI("No saved settings, using defaults");
  updateFilterCoefficients();

  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) rtc_gpio_deinit(MY_BUTTON);
  pinMode(MY_BUTTON, INPUT_PULLUP);
  if constexpr (VBUS_SENSE_PIN >= 0) pinMode(VBUS_SENSE_PIN, INPUT);
  button_raw_state = button_state = digitalRead(MY_BUTTON);
  button_ignore_release = (button_state == LOW);      // still held from the wake up
  last_button_change_us = micros();

  releaseSleepPinPair(MY_I2C_SDA, MY_I2C_SCL);
  releaseSleepPinPair(MY_MPRLS_EOC, MY_MPRLS_RST);
#ifdef NEOPIXEL_POWER
  restorePowerEnable(static_cast<gpio_num_t>(NEOPIXEL_POWER));
#endif
#ifdef PIN_I2C_POWER
  restoreStemmaPower();
#endif
  applyProfileClock(settings);

  initBatteryGauge();
  if (batteryGaugeInitialized && !externalPowerPresent()) {
    // Allow a new conversion after waking or disabling hibernate.
    delay(GAUGE_WAKE_SAMPLE_MS);
    sampleBattery();
  }
  bootGaugeReady = batteryGaugeInitialized;
  if (!batteryStartupAllowed()) {
    batteryStartupBlocked = true;
    requestDeepSleep("Battery below startup threshold", false, true);
    return;
  }
  lowBatteryWakeLock = false;
  serialTrigger(STETHOSCOPE_BOOT_PAUSE_MS);

  // Probe the other peripherals before their drivers report a less specific failure.
  static const struct { const char *name; uint8_t addr; const char *effect; } i2cParts[] = {
    {"Pressure sensor MPRLS",  MPR_I2C_ADDRESS,   "no pressure, only the audio runs"},
    {"Audio codec ES8388",     MY_ES8388ADDR,     "no audio, only the pressure runs"}
  };
  for (const auto &part : i2cParts) {
    Wire.beginTransmission(part.addr);
    const bool present = Wire.endTransmission() == 0;
    if (!present) LOGW("%s not found at I2C address 0x%02X: %s", part.name, part.addr, part.effect);
  }

  const bool run = settings.autostart && settings.mode != APP_MODE_OFF;
  applyProfileDevices(settings, run, true);
  bootOledDetected = oledReady;
  if (!oledReady) LOGW("OLED unavailable, retrying in the background");
  applyProfileRadio();

  LOGI("Booting in configured mode. Send ? for help.");
  bootAudioReady = audioInitialized;
  bootPressureReady = pressureInitialized;
  bootBleReady = ble_on;
  awakeStartMs = millis();
}

// ===================== MAIN LOOP =====================

void loop() {
  ++foregroundPasses;
  if (batteryStartupBlocked) {
    if (replyAction == ReplyAction::None) {
      const uint32_t now = millis();
      serviceBatteryGauge(now);
      if (batteryStartupAllowed()) ESP.restart();
      if (!batteryGaugeSettling && now - sleepRejectedMs >= SLEEP_RETRY_MS)
        requestDeepSleep("Battery below startup threshold", false, true);
    }
    firmwareDiagnostics.drain();
    drainUsb();
    serviceReplyAction();
    delay(10);
    return;
  }
  serviceButton(micros());
  refreshBleSession(millis());
  refreshTelemetryStreams();
  if (bleSessionReady()) serviceCommands(ble, ble_lr, ble_input_buff, ble_out_buff, CommandSource::Ble);
  serviceCommands(Serial, serial_lr, serial_input_buff, usb_out_buff, CommandSource::Usb);

  unsigned long currentTime = millis();

  // ------------------------------------

  if (currentTime - awakeStartMs >= AUTO_SHUTOFF_MS) {
     requestDeepSleep("Auto shutoff");
  }

  // ------------------------------------
  // Read pressure data. update() returns at once when nothing is due. The driver drops bad readings and queues the good
  // ones with the time they were taken. Pressure is converted with the zero and calibration the driver holds.
  if (pressureRunning) {
    const uint32_t pressureStartedUs = micros();
    mpr.update();
    MprSample s;
    while (mpr.pop(s)) {
      ++pressureAccepted;
      pressureSampleUs = s.t_us;
      pressureSampleValid = true;
      pressureCounts = s.counts;
      // The time between two readings comes from the driver's time stamps: the loop does not run at exactly the reading
      // interval and dropped bad readings make gaps. The first reading after a start only starts the low-pass.
      const float dt = (float)(uint32_t)(s.t_us - pressurePrevUs) * 1.0e-6f;
      pressurePrevUs = s.t_us;

      // mmHg = (counts - zero) * scale / p_cal, then the low-pass (first order: y += alpha * (x - y),
      // alpha = 1 - exp(-2 * pi * fc * dt)), then values below 0 are shown as 0
      float p = mpr.toPressure(s);
      if (settings.p_lp_en) {
        if (!pressureFilterValid) { pressureFiltered = p; pressureFilterValid = true; }
        else                      pressureFiltered += (1.0f - expf(-2.0f * PI * settings.p_lp_fc * dt)) * (p - pressureFiltered);
        p = pressureFiltered;
      } else {
        pressureFilterValid = false;
      }
      pressure_mmHg = (p < 0.0f) ? 0.0f : p;

      if (++pressureDecimCount >= settings.p_decim) {   // every p_decim-th reading is output
        pressureDecimCount = 0;
        if (appMode == APP_MODE_BOTH) {
          publishPressureTelemetry(pressure_mmHg, true, s.t_us);
        } else if (appMode == APP_MODE_PRESSURE) {
          const auto streams = snapshotTelemetry();
          const uint16_t factors[] = {settings.usb_decim, settings.ble_decim};
          uint8_t due = 0;
          for (size_t link = 0; link < 2; ++link) {
            if (pressureLinkDecimators[link].firstDue(factors[link], streams.links & TELEMETRY_LINKS[link], 1) == 0) {
              due |= TELEMETRY_LINKS[link];
            }
          }
          if (due) {
            const int length = snprintf(line, sizeof(line), "%.1f\n", pressure_mmHg);
            if (length > 0 && (size_t)length < sizeof(line)) {
              for (size_t link = 0; link < 2; ++link) {
                if (due & TELEMETRY_LINKS[link])
                  queueTelemetryBlock(link, line, length, streams.generation[link], PRESSURE_ROWS);
              }
            }
          }
        }
      }
      updateOLED = true;
    }

    // Errors, reported like the ES8388 ones: logged when they appear, again every PRESSURE_REPORT_MS while they last, and
    // when they are gone. The i command shows the totals. The driver counts per kind of error, the bits that changed
    // since the last check say what happened. Bad readings (errors) are marked on the display, warnings are only logged.
    if (currentTime - pressureCheckMs >= PRESSURE_CHECK_MS) {
      pressureCheckMs = currentTime;
      const MprStats st = mpr.stats();
      const uint32_t badNow = st.bad - pressureStatsPrev.bad;
      uint16_t mask = 0;
      for (uint8_t b = 0; b < MPR::ERROR_BITS; b++) {
        if (st.err_hist[b] != pressureStatsPrev.err_hist[b]) mask |= (uint16_t)(1U << b);
      }
      pressureStatsPrev = st;

      if (mask) {
        lastMprError = mask;
        lastMprI2cStatus = mpr.lastI2CResult();
        pressureEpisodeBad += badNow;
        if (!pressureErrActive || (currentTime - pressureReportMs) >= PRESSURE_REPORT_MS) {
          char msg[128];
          MPR::errorString(mask, msg, sizeof(msg));
          if (badNow) LOGE("MPR: %s | %lu bad readings, status 0x%02X, I2C: %s, sensor resets %lu, I2C restarts %lu", msg, (unsigned long)pressureEpisodeBad,
                           (unsigned)mpr.status(), MPR::i2cResultString(mpr.lastI2CResult()), (unsigned long)st.resets, (unsigned long)st.bus_restarts);
          else        LOGW("MPR: %s | last reading %lu counts (nominal %lu..%lu)", msg, (unsigned long)pressureCounts,
                           (unsigned long)mpr.minCounts(), (unsigned long)mpr.maxCounts());
          pressureReportMs = currentTime;
        }
        if (!pressureErrActive) updateOLED = true;
        pressureErrActive = true;
      } else if (pressureErrActive) {
        LOGI("MPR: recovered after %lu bad readings", (unsigned long)pressureEpisodeBad);
        pressureErrActive = false;
        pressureEpisodeBad = 0;
        updateOLED = true;
      }
    }
    pressureServiceMaxUs = max(pressureServiceMaxUs, (uint32_t)(micros() - pressureStartedUs));
  } // end pressure reading

  if (sharedI2cCheckPending) {
    const bool verified = verifySharedI2c();
    static uint32_t lastReportMs = 0;
    const uint32_t now = millis();
    if (lastReportMs == 0 || now - lastReportMs >= 5000) {
      printI2cRecovery(firmwareDiagnostics, verified ? LOG_LEVEL_INFO : LOG_LEVEL_WARN);
      lastReportMs = now;
    }
  }

  // ------------------------------------
  // Read battery level
  if (replyAction == ReplyAction::None && serviceBatteryGauge(millis())) {
    updateOLED = true;                              // the screens only write the display when a value changed
    static bool lowLogged = false;
    const bool low = (batteryPercent >= 0.0f && batteryPercent < BATTERY_LOW_PERCENT);
    if (low && !lowLogged) LOGW("Low battery: %.0f %%", batteryPercent);
    lowLogged = low;

    if (batteryNeedsShutdown(millis())) requestDeepSleep("Battery below shutdown threshold", false, true);
  } // end battery read

  // ------------------------------------
  serviceOled(millis());

  // ------------------------------------
  // Output
  firmwareDiagnostics.drain();
  bleDiagnostics.drain();
  drainUsb();
  drainBle();
  if (ble_on && bleSessionReady()) ble.update();
  checkBleProgress(millis());
  serviceReplyAction();
  delay(1);   // 1 ms tick: the idle task runs (yield() returned at once and kept this core at 100 %); everything above is fine with 1 kHz

} // end loop()
