/******************************************************************************************************/
// MPRLS Pressure Test: diagnostics, zeroing, pressure in mmHg
//
// Uses the MPR driver (github.com/uutzinger/Arduino_MPR, library UUtzinger_MPR). The driver does the
// conversions (EOC interrupt or status polling), the error classification and the recovery
// (retry, RST pulse, I2C bus restart). This sketch adds what is specific to the Stethoscope cuff sensor.
//
// What it does after power up (cuff open to air, sensor not moving):
//  1. Diagnostics: bus, status byte, EOC pin (if wired), conversion time, read success rate,
//     offset of the counts from the expected zero and noise. Each check prints PASS, WARN or FAIL with a hint.
//  2. Zero: averages ZERO_SAMPLES readings, checks they are stable and near the expected zero, retries if not.
//  3. Reports pressure in mmHg as "pressure_mmHg:<value>,counts:<value>" (Arduino Serial Plotter compatible).
//
// mmHg = (counts - zero) * (P_MAX / (MAX_COUNTS - MIN_COUNTS)) / P_CAL, the calibration the Stethoscope firmware uses.
//
// Serial commands:
//   .  start / stop the pressure stream (errors and statistics are still reported)
//   z  zero again (cuff open to air)
//   d  run diagnostics again (includes the RST test)
//   c  reset the sensor chip (RST pulse), reports the result
//   t  test the sensor RST pin only
//   r  reset the microcontroller (software restart, the sketch starts again from the beginning)
//   h  help
//
// RST pin test (part of the diagnostics, or command t):
//  1. RST is held low and the sensor address is probed: a sensor in reset should not answer.
//     If it still answers, the test fails: RST is probably not connected (the sensor pulls it high internally).
//  2. RST is released and the driver reset is run (pulse, wait for a valid status byte).
//  3. Readings must resume afterwards.
//
// Runtime error handling:
//  - the driver drops bad readings and recovers by itself, this sketch only reports what the driver counted
//  - an error is reported when it appears, repeated every REPORT_MS while it lasts,
//    and a message is printed when it clears (with the number of bad readings)
//  - at start-up the sketch keeps looking for the sensor and lists the I2C devices it does find
//
// How to read the errors (the driver also prints a hint for each error):
//  - "bus reads all ones" (status 0xFF): sensor is not driving the bus. Check solder joints, VIN, GND,
//    SDA/SCL pins and pull-ups. This is a wiring problem, not a sensor measurement problem.
//  - "math saturation" with a valid status (0x41): sensor answers, but its internal math overflowed
//    (pressure beyond range). With the port open to air this suggests a damaged sensor.
//  - "command write failed": NACK on address means nothing answers at that address.
//
// Libraries: UUtzinger_MPR, UUtzinger_RingBuffer (used by the driver), UUtzinger_logger
//
// Urs Utzinger 2024
/******************************************************************************************************/

#include <Wire.h>
#include <math.h>
#include <MPR.h>
#include <logger.h>

// Serial
#define BAUD_RATE          500000     // Up to 2,000,000 on ESP32, however more than 500 kBaud might be unreliable

// Define I2C pins for ESP32-S3 Feather if not predefined
#ifndef SDA
  #define SDA 3
#endif
#ifndef SCL
  #define SCL 4
#endif

// Feather pin names, in case the board definition does not have them
#ifndef D10
  #define D10 10
#endif
#ifndef D11
  #define D11 11
#endif

TwoWire myWire = TwoWire(0); // Create a TwoWire instance

/*
 * MPRLS0300YG: gage sensor, 0 .. 300 mmHg (5.80104 PSI), transfer function B.
 *  - the nominal counts are 2.5 % .. 22.5 % of 2^24 = 419430 .. 3774873
 *  - zero pressure (cuff open to air) is expected at MIN_COUNTS, the sensors we measured read 413800..414000
 *
 * pressure = (counts - zero) * P_MAX / (MAX_COUNTS - MIN_COUNTS) * driver calibration factor
 */
constexpr uint32_t MIN_COUNTS = 414000UL;    // measured, nominal 419430
constexpr uint32_t MAX_COUNTS = 3774874UL;

// Sensor pins: -1 = not connected. The Stethoscope firmware uses Feather D10 for EOC and D11 for RST.
constexpr int8_t EOC_PIN = D10;
constexpr int8_t RST_PIN = D11;

// Calibration, same as the Stethoscope firmware: mmHg = (counts - zero) / (counts per mmHg * P_CAL).
// The driver multiplies by its calibration factor, so it gets 1 / P_CAL.
constexpr float P_CAL = 0.9762f;

MPRBuffer<32> mpr(MprRange::R_0300YG, MprTransfer::B, MprUnit::MMHG, MPR_I2C_ADDRESS, EOC_PIN, RST_PIN);

// Output
constexpr uint32_t READ_INTERVAL_US   = 10000UL; // sensor readings, up to 160 per second possible
constexpr uint32_t OUTPUT_INTERVAL_MS = 100UL;   // lines printed
constexpr float    LP_FC_HZ           = 2.0f;    // low-pass cutoff on the displayed pressure, as the firmware default
const float        LP_ALPHA           = 1.0f - expf(-2.0f * (float)PI * LP_FC_HZ * (float)READ_INTERVAL_US * 1e-6f);
constexpr uint32_t STATS_MS           = 10000UL; // statistics line while running
constexpr uint32_t CHECK_MS           = 1000UL;  // how often the driver error counters are looked at
constexpr uint32_t REPORT_MS          = 5000UL;  // repeat an ongoing error this often

// Diagnostics and zeroing limits. Defaults are plausible values, adjust after looking at your sensors.
constexpr uint16_t DIAG_SAMPLES       = 200U;    // readings taken by the diagnostics
constexpr uint16_t ZERO_SAMPLES       = 100U;    // readings averaged to find the zero
constexpr uint8_t  ZERO_RETRIES       = 5U;
constexpr uint32_t COLLECT_TIMEOUT_MS = 10000UL; // give up collecting readings after this long
constexpr uint32_t ZERO_BAND_COUNTS   = (MAX_COUNTS - MIN_COUNTS) / 50U;  // open to air the counts must be this close to MIN_COUNTS (2% of span, about 6 mmHg)
constexpr float    ZERO_STD_MAX_MMHG  = 2.0f;    // zero rejected if readings scatter more than this (cuff moving or pressurized)
constexpr float    NOISE_WARN_MMHG    = 1.0f;    // diagnostics noise limits (standard deviation)
constexpr float    NOISE_FAIL_MMHG    = 5.0f;
constexpr uint32_t CONV_WARN_US       = 15000UL; // conversion slower than this is suspicious

// State
float    mmhg_per_count  = 0.0f;         // set in setup() once the driver is configured
bool     zero_ok         = false;        // zero was measured and passed the stability checks
float    filtered        = 0.0f;         // low-passed pressure, mmHg
bool     filter_valid    = false;
bool     streaming       = false;        // pressure lines are printed, off at start, toggled with .
uint32_t last_counts     = 0U;           // newest raw reading
uint32_t last_out_ms     = 0U;
uint32_t last_check_ms   = 0U;
uint32_t last_report_ms  = 0U;
uint32_t last_stats_ms   = 0U;
uint32_t good_stats      = 0U;           // good readings at the last statistics line
uint32_t ep_bad          = 0U;           // bad readings in the current error episode
bool     in_error        = false;
MprStats prev_stats;                     // driver counters at the last check

// Collects n good readings (waits at most COLLECT_TIMEOUT_MS). Returns the number collected.
// Mean and standard deviation of the counts are computed relative to the first reading to keep float precision.
uint16_t collect(uint16_t n, float &mean, float &sd, uint32_t &cmin, uint32_t &cmax) {

  uint16_t got = 0U;
  float    s1 = 0.0f, s2 = 0.0f;
  uint32_t x0 = 0U;
  cmin = 0xFFFFFFFFUL;
  cmax = 0U;

  mpr.clear();
  uint32_t t0 = millis();
  while ( (got < n) && ((millis() - t0) < COLLECT_TIMEOUT_MS) ) {
    mpr.update();
    MprSample s;
    while ( (got < n) && mpr.pop(s) ) {
      if (got == 0U) { x0 = s.counts; }
      float d = (float)((int32_t)s.counts - (int32_t)x0);
      s1 += d; s2 += d * d;
      if (s.counts < cmin) { cmin = s.counts; }
      if (s.counts > cmax) { cmax = s.counts; }
      got++;
    }
    delay(1);   // let other tasks run
  }

  mean = (got > 0U) ? (float)x0 + s1 / (float)got : 0.0f;
  float var = (got > 1U) ? (s2 - s1 * s1 / (float)got) / (float)(got - 1U) : 0.0f;
  sd   = (var > 0.0f) ? sqrtf(var) : 0.0f;
  return got;
}

// Tests the sensor RST pin. Returns 0 = PASS, 2 = FAIL (SKIP counts as PASS). Prints each result.
// Called from the diagnostics and from the t command.
uint8_t testReset() {

  if (RST_PIN < 0) { LOGln("[SKIP] RST pin not configured (RST_PIN = -1)"); return 0U; }

  uint8_t result = 0U;
  mpr.stop();                                    // no conversion running while RST is low
  MprStats r0 = mpr.stats();

  // 1. Held low the sensor should not answer on the bus
  pinMode(RST_PIN, OUTPUT);
  digitalWrite(RST_PIN, LOW);
  delay(MPR_RST_LOW_MS);
  myWire.beginTransmission(MPR_I2C_ADDRESS);
  uint8_t rc_low = myWire.endTransmission();
  digitalWrite(RST_PIN, HIGH);
  delay(MPR_RST_WAIT_MS);
  if (rc_low != 0U) { LOGln("[PASS] RST pin %d low: sensor stopped answering (%s)", (int)RST_PIN, MPR::i2cResultString(rc_low)); }
  else { LOGln("[FAIL] RST pin %d low: sensor still answers, so RST does not reset it. RST wire may be open or on the wrong pin.", (int)RST_PIN); result = 2U; }

  // 2. Driver reset: pulse, then a valid status byte must come back
  bool ok = mpr.reset();
  MprStats r1 = mpr.stats();
  char msg[96];
  MPR::statusString(mpr.status(), msg, sizeof(msg));
  if (ok && (r1.resets == r0.resets + 1U)) { LOGln("[PASS] RST pulse: sensor answers again, status: %s", msg); }
  else { LOGln("[FAIL] RST pulse: no valid status afterwards (status: %s, I2C: %s). Check the RST wire and power.", msg, MPR::i2cResultString(mpr.lastI2CResult())); result = 2U; }

  // 3. Readings resume
  mpr.start(READ_INTERVAL_US);
  float    mean, sd;
  uint32_t cmin, cmax;
  uint16_t got = collect(20U, mean, sd, cmin, cmax);
  if (got == 20U) { LOGln("[PASS] Readings resume after reset: %u of 20 good", (unsigned)got); }
  else { LOGln("[FAIL] Readings after reset: only %u of 20 good", (unsigned)got); result = 2U; }

  return result;
}

// Checks the sensor and prints PASS / WARN / FAIL for each check. Sensor must be open to air and still.
// The driver counters run from power up, the checks use the difference to the counters at the start.
void runDiagnostics() {

  uint8_t fails = 0U, warns = 0U;
  char    msg[96];
  LOGln("=== MPRLS diagnostics (sensor must be open to air and not moving) ===");

  // 1. Bus and status byte
  bool ok = mpr.begin(myWire);
  MPR::statusString(mpr.status(), msg, sizeof(msg));
  if (ok) { LOGln("[PASS] Status: %s", msg); }
  else {
    LOGln("[FAIL] Status: %s, I2C: %s. Check wiring, power, pull-ups and address.", msg, MPR::i2cResultString(mpr.lastI2CResult()));
    fails++;
  }
  LOGln("       mode: %s", (mpr.mode() == MprMode::EOC_INTERRUPT) ? "EOC interrupt" : "status polling");

  // 2. Series of readings
  mpr.start(READ_INTERVAL_US);
  MprStats s0 = mpr.stats();
  float    mean, sd;
  uint32_t cmin, cmax;
  uint16_t got = collect(DIAG_SAMPLES, mean, sd, cmin, cmax);
  MprStats s1  = mpr.stats();

  float good_pct = 100.0f * (float)got / (float)DIAG_SAMPLES;
  if      (got == DIAG_SAMPLES) { LOGln("[PASS] Readings: %u of %u good", (unsigned)got, (unsigned)DIAG_SAMPLES); }
  else if (good_pct >= 90.0f)   { LOGln("[WARN] Readings: only %u of %u good (%.0f%%)", (unsigned)got, (unsigned)DIAG_SAMPLES, good_pct); warns++; }
  else                          { LOGln("[FAIL] Readings: only %u of %u good (%.0f%%)", (unsigned)got, (unsigned)DIAG_SAMPLES, good_pct); fails++; }
  for (uint8_t b = 0U; b < MPR::ERROR_BITS; b++) {
    uint32_t cnt = s1.err_hist[b] - s0.err_hist[b];
    if (cnt) { LOGln("       %lu x %s\n         hint: %s", (unsigned long)cnt, MPR::errorName(b), MPR::errorHint(b)); }
  }

  if (got > 0U) {
    // 3. Offset from expected zero
    float off = mean - (float)MIN_COUNTS;
    if (fabsf(off) <= (float)ZERO_BAND_COUNTS) { LOGln("[PASS] Zero offset: mean %.0f counts, %+.0f from expected %lu (%+.2f mmHg)", mean, off, (unsigned long)MIN_COUNTS, off * mmhg_per_count); }
    else { LOGln("[WARN] Zero offset: mean %.0f counts is %+.0f from expected %lu (%+.1f mmHg). Cuff not open to air, or sensor offset is large.", mean, off, (unsigned long)MIN_COUNTS, off * mmhg_per_count); warns++; }

    // 4. Stuck values
    if (cmax == cmin && got > 10U) { LOGln("[FAIL] Counts constant at %lu: sensor output is stuck.", (unsigned long)cmin); fails++; }
    else if (cmin == 0U || cmax >= 0xFFFFFFUL) { LOGln("[FAIL] Counts reach %lu..%lu: rail value, sensor or wiring faulty.", (unsigned long)cmin, (unsigned long)cmax); fails++; }

    // 5. Noise
    float noise = sd * mmhg_per_count;
    if      (noise <= NOISE_WARN_MMHG) { LOGln("[PASS] Noise: std %.1f counts (%.2f mmHg), range %lu..%lu", sd, noise, (unsigned long)cmin, (unsigned long)cmax); }
    else if (noise <= NOISE_FAIL_MMHG) { LOGln("[WARN] Noise: std %.1f counts (%.2f mmHg) is high. Sensor moving or pressurized? Supply noise?", sd, noise); warns++; }
    else                               { LOGln("[FAIL] Noise: std %.1f counts (%.2f mmHg) is very high. Pressure unstable, or sensor/supply faulty.", sd, noise); fails++; }

    // 6. Conversion time (driver keeps min, max and mean since power up)
    if (s1.good > 0U) {
      if (s1.conv_max_us <= CONV_WARN_US) { LOGln("[PASS] Conversion time since power up: %lu..%lu us, mean %.0f us", (unsigned long)s1.conv_min_us, (unsigned long)s1.conv_max_us, s1.conv_mean_us); }
      else { LOGln("[WARN] Conversion time since power up: up to %lu us, mean %.0f us. Slow bus or sensor?", (unsigned long)s1.conv_max_us, s1.conv_mean_us); warns++; }
    }
  }

  // 7. EOC pin
  if (EOC_PIN >= 0) {
    uint32_t eoc_to  = s1.eoc_timeouts - s0.eoc_timeouts;
    uint32_t eoc_low = s1.eoc_low_seen - s0.eoc_low_seen;
    if (eoc_to == 0U && eoc_low == 0U) { LOGln("[PASS] EOC pin %d signalled every conversion", (int)EOC_PIN); }
    else { LOGln("[FAIL] EOC pin %d: %lu time-outs, %lu times low although data was ready: check the EOC wire.", (int)EOC_PIN, (unsigned long)eoc_to, (unsigned long)eoc_low); fails++; }
  } else {
    LOGln("[SKIP] EOC pin not configured (EOC_PIN = -1)");
  }

  // 8. RST pin
  uint8_t rst = testReset();
  if (rst == 2U) { fails++; }

  if      (fails > 0U) { LOGln("=== Result: FAIL (%u failed, %u warnings) ===", (unsigned)fails, (unsigned)warns); }
  else if (warns > 0U) { LOGln("=== Result: PASS with %u warnings ===", (unsigned)warns); }
  else                 { LOGln("=== Result: PASS ==="); }
}

// Measures the zero: ZERO_SAMPLES readings must be mostly good, stable and close to MIN_COUNTS.
// Retries ZERO_RETRIES times. A zero that never passes is kept if there is no better one, but flagged.
void zeroSensor() {

  LOGln("=== Zeroing: cuff must be open to air and the sensor still ===");
  float    mean = 0.0f, sd = 0.0f;
  uint32_t cmin, cmax;
  uint16_t got  = 0U;

  mpr.start(READ_INTERVAL_US);
  for (uint8_t attempt = 1U; attempt <= ZERO_RETRIES; attempt++) {
    got = collect(ZERO_SAMPLES, mean, sd, cmin, cmax);
    float std_mmhg = sd * mmhg_per_count;
    float off      = mean - (float)MIN_COUNTS;

    if (got < (ZERO_SAMPLES * 4U) / 5U) {
      LOGW("Zero attempt %u/%u: only %u of %u readings good (status 0x%02X).", (unsigned)attempt, (unsigned)ZERO_RETRIES, (unsigned)got, (unsigned)ZERO_SAMPLES, (unsigned)mpr.status());
    } else if (std_mmhg > ZERO_STD_MAX_MMHG) {
      LOGW("Zero attempt %u/%u: readings scatter %.2f mmHg (limit %.1f). Cuff moving or pressurized?", (unsigned)attempt, (unsigned)ZERO_RETRIES, std_mmhg, ZERO_STD_MAX_MMHG);
    } else if (fabsf(off) > (float)ZERO_BAND_COUNTS) {
      LOGW("Zero attempt %u/%u: mean %.0f counts is %+.0f from expected %lu (%+.1f mmHg). Cuff open to air?", (unsigned)attempt, (unsigned)ZERO_RETRIES, mean, off, (unsigned long)MIN_COUNTS, off * mmhg_per_count);
    } else {
      mpr.setZero(mean);
      zero_ok      = true;
      filter_valid = false;
      LOGln("Zero set: %.1f counts (%+.2f mmHg from nominal), scatter %.2f mmHg, %u readings.", mean, off * mmhg_per_count, std_mmhg, (unsigned)got);
      return;
    }
    delay(1000);
  }

  // Never passed
  if (!zero_ok && got > 0U) { mpr.setZero(mean); }   // best available, better than the nominal zero
  filter_valid = false;
  LOGE("Zero NOT verified after %u attempts, using %.1f counts%s. Fix the cause and send z.", (unsigned)ZERO_RETRIES, mpr.zero(), zero_ok ? " (previous zero kept)" : "");
}

// Prints the help screen. Called at start-up and by the ? and h commands.
void helpMenu() {
  LOGln("================================================================================");
  LOGln("| MediBrick Stethoscope MPRLS Pressure Test                                    |");
  LOGln("================================================================================");
  LOGln("| GENERAL                                | STREAM AND ZERO                     |");
  LOGln("|----------------------------------------|-------------------------------------|");
  LOGln("| ?, h: help screen                      | .: toggle pressure stream on/off    |");
  LOGln("| d: run diagnostics (incl. RST test)    | z: zero (cuff open to air, still)   |");
  LOGln("|                                        | Output: pressure_mmHg,counts        |");
  LOGln("|========================================|=====================================|");
  LOGln("| RESET                                  | TEST                                |");
  LOGln("|----------------------------------------|-------------------------------------|");
  LOGln("| c: reset sensor chip (RST pulse)       | t: test the RST pin only            |");
  LOGln("| r: reset microcontroller               |    (also part of d)                 |");
  LOGln("================================================================================");
}

void setup() {

  Serial.begin(BAUD_RATE);
  Serial.setTimeout(1000);      // default is 1000

  // Give the user time to open the serial terminal and the cuff, any character skips the wait
  uint32_t startTime = millis();
  Serial.println(); Serial.println("Open the cuff to air and keep the sensor still. Starting in 5 seconds, skip by sending enter");
  helpMenu();
  while ( !Serial.available() && ((millis() - startTime) < 5000UL) ) { delay(500); }
  while (Serial.available()) { Serial.read(); }   // clear the serial input buffer

  myWire.begin(SDA, SCL);                          // SDA, SCL
  myWire.setClock(MPR_I2C_REGULAR);                // we need to use the slowest of all sensors
  myWire.setTimeOut(MPR_I2C_DEFAULTSTRETCH);       // and the largest stretch time of all sensors
  LOGln("I2C setup complete, SDA=%d SCL=%d.", (int)SDA, (int)SCL);

  // Driver configuration: measured counts range and calibration, then counts to mmHg is a constant factor
  mpr.setCountsRange(MIN_COUNTS, MAX_COUNTS);
  mpr.setCal(1.0f / P_CAL);
  mmhg_per_count = mpr.toPressure(MIN_COUNTS + 1U) - mpr.toPressure(MIN_COUNTS);

  // Look for the sensor, keep trying (wiring can be fixed while the sketch is running)
  bool listed = false;
  while (true) {
    myWire.beginTransmission(MPR_I2C_ADDRESS);
    uint8_t rc = myWire.endTransmission();
    if (rc == 0) { break; }

    LOGE("No MPR sensor at 0x%02X: %s (code %u). Retrying every second.",
         (unsigned)MPR_I2C_ADDRESS, MPR::i2cResultString(rc), (unsigned)rc);

    if (!listed) {   // once: list what does answer on the bus
      uint8_t found = 0U;
      for (uint8_t a = 0x08U; a < 0x78U; a++) {
        myWire.beginTransmission(a);
        if (myWire.endTransmission() == 0) { LOGW("I2C device found at 0x%02X", (unsigned)a); found++; }
      }
      if (found == 0U) { LOGW("No I2C device answers at all: check SDA/SCL wiring, pull-ups and power."); }
      listed = true;
    }
    delay(1000);
  }

  runDiagnostics();
  zeroSensor();
  LOGln("Running. Send . to start the pressure stream, ? for help.");

  prev_stats     = mpr.stats();
  good_stats     = prev_stats.good;
  last_check_ms  = millis();
  last_stats_ms  = last_check_ms;
}

void loop() {

  // Commands
  while (Serial.available()) {
    char c = Serial.read();
    if      (c == 'z') { zeroSensor(); }
    else if (c == 'd') { runDiagnostics(); }
    else if (c == 'c') {
      char msg[96];
      mpr.stop();
      bool ok = mpr.reset();
      MPR::statusString(mpr.status(), msg, sizeof(msg));
      if (ok) { LOGln("Sensor chip reset OK, status: %s", msg); }
      else    { LOGE("Sensor chip reset failed, status: %s, I2C: %s%s", msg, MPR::i2cResultString(mpr.lastI2CResult()), (RST_PIN < 0) ? " (RST_PIN not configured)" : ""); }
      mpr.start(READ_INTERVAL_US);
      filter_valid = false;
    }
    else if (c == 't') { testReset(); }
    else if (c == 'r') { LOGln("Restarting microcontroller..."); Serial.flush(); delay(100); ESP.restart(); }
    else if (c == '.') { streaming = !streaming; LOGln("Stream %s", streaming ? "started" : "stopped"); }
    else if ((c == 'h') || (c == '?')) { helpMenu(); }
    else               { continue; }
    prev_stats    = mpr.stats();     // diagnostics and zeroing are not part of the running statistics
    good_stats    = prev_stats.good;
    last_check_ms = millis();
    last_stats_ms = last_check_ms;
    in_error      = false;
    ep_bad        = 0U;
  }

  // Driver: conversions, error classification, recovery. Samples are only produced for good readings.
  mpr.update();
  uint32_t now = millis();
  MprSample s;
  while (mpr.pop(s)) {
    float p = mpr.toPressure(s);
    // Low-pass on the pressure, started with the first reading
    if (filter_valid) { filtered += LP_ALPHA * (p - filtered); }
    else              { filtered = p; filter_valid = true; }
    last_counts = s.counts;
  }

  if (streaming && filter_valid && ((now - last_out_ms) >= OUTPUT_INTERVAL_MS)) {
    last_out_ms = now;
    LOGln("pressure_mmHg:%.2f,counts:%lu", filtered, (unsigned long)last_counts);
  }

  // Error reporting from the driver counters: on appearance, repeated while the error lasts, with a message when it clears
  if ((now - last_check_ms) >= CHECK_MS) {
    last_check_ms = now;
    MprStats st   = mpr.stats();
    uint32_t dbad = st.bad - prev_stats.bad;

    uint16_t mask = 0U;                                   // error and warning bits seen since the last check
    for (uint8_t b = 0U; b < MPR::ERROR_BITS; b++) { if (st.err_hist[b] != prev_stats.err_hist[b]) { mask |= (uint16_t)(1U << b); } }

    if (mask) {
      ep_bad += dbad;
      if (!in_error || ((now - last_report_ms) >= REPORT_MS)) {
        char msg[128];
        MPR::errorString(mask, msg, sizeof(msg));
        if (dbad) { LOGE("MPR: %s | %lu bad readings, status 0x%02X, I2C: %s, resets %lu, I2C restarts %lu",
                         msg, (unsigned long)ep_bad, (unsigned)mpr.status(), MPR::i2cResultString(mpr.lastI2CResult()),
                         (unsigned long)st.resets, (unsigned long)st.bus_restarts); }
        else      { LOGW("MPR: %s | counts %lu (expected %lu..%lu)", msg, (unsigned long)last_counts, (unsigned long)mpr.minCounts(), (unsigned long)mpr.maxCounts()); }
        last_report_ms = now;
      }
      in_error = true;
    } else if (in_error) {
      LOGI("MPR: recovered after %lu bad readings.", (unsigned long)ep_bad);
      in_error = false;
      ep_bad   = 0U;
    }
    prev_stats = st;

    // Statistics
    if ((now - last_stats_ms) >= STATS_MS) {
      LOGln("MPR: %.0f readings/s, good %lu, bad %lu, resets %lu, I2C restarts %lu, zero %.0f counts %s%s",
            1000.0f * (float)(st.good - good_stats) / (float)(now - last_stats_ms), (unsigned long)st.good, (unsigned long)st.bad,
            (unsigned long)st.resets, (unsigned long)st.bus_restarts, mpr.zero(), zero_ok ? "(ok)" : "(NOT VERIFIED, send z)",
            (EOC_PIN >= 0 && st.eoc_low_seen) ? ", EOC low seen" : "");
      last_stats_ms = now;
      good_stats    = st.good;
    }
  }

}
