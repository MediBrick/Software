/*
  Basic test of the MPR MicroPressure Sensor with transfer function other than default 'A'
  Uses the MPR driver (github.com/uutzinger/Arduino_MPR, library UUtzinger_MPR) with a measured zero and
  calibration factor. Prints pressure in mmHg and the averaged raw counts.

  Output: "<mmHg> mmHg <averaged counts> counts"

  By: Urs Utzinger
  Date: November 2024
*/

#include <Wire.h>
#include <MPR.h>

#define BAUD_RATE          500000     // Up to 2,000,000 on ESP32, however more than 500 kBaud might be unreliable

// I2C speed
#define I2C_SPEED           400000     // 400,000, 100,000 50,000
#define I2C_STRETCH             50     //  50, 200 ms, typical is 230 micro seconds
#ifndef SDA
  #define SDA 3
#endif
#ifndef SCL
  #define SCL 4
#endif
TwoWire myWire = TwoWire(0);           // Create a TwoWire instance

// Example for MPRLS0300YG pressure sensor used to measure blood pressure in mmHg
// 300mmHg = 5.80104 PSI is max pressure, transfer function B
#define EOC_PIN -1                     // -1: not connected, driver polls the status byte
#define RST_PIN -1

// Calibration, see Calibration data in project folder
constexpr float    P_MAX                = 300.0f;                  // mmHg, full scale of the sensor
constexpr uint32_t ZERO_COUNTS          = 415485UL;                // counts at zero pressure
constexpr float    CAL_PSI_PER_COUNT    = 1.7902E-06f;             // measured, nominal is 5.80104 PSI / (MAX_COUNTS - MIN_COUNTS)
constexpr float    MMHG_PER_PSI         = 51.7149f;
constexpr float    CAL_MMHG_PER_COUNT   = CAL_PSI_PER_COUNT * MMHG_PER_PSI;

constexpr uint32_t READ_INTERVAL_US     = 2UL * 6250UL;            // 6250 us = 160 Hz is the maximum rate
constexpr float    AVG_ALPHA            = 0.01f;                   // counts average: avg += alpha * (reading - avg)

MPRBuffer<32> mpr(MprRange::R_0300YG, MprTransfer::B, MprUnit::MMHG, MPR_I2C_ADDRESS, EOC_PIN, RST_PIN);

float avg       = 0.0f;
bool  avg_valid = false;

void setup() {
  Serial.begin(BAUD_RATE);

  myWire.begin(SDA, SCL);
  myWire.setClock(I2C_SPEED);
  myWire.setTimeOut(I2C_STRETCH);

  if (!mpr.begin(myWire)) {
    char msg[96];
    MPR::statusString(mpr.status(), msg, sizeof(msg));
    Serial.printf("Cannot connect to MicroPressure sensor. Status: %s, I2C: %s\n", msg, MPR::i2cResultString(mpr.lastI2CResult()));
    while (1) { delay(1000); }
  }

  // The driver computes mmHg = (counts - zero) * P_MAX / (maxCounts - minCounts) * cal.
  // Choose cal such that mmHg per count is the measured CAL_MMHG_PER_COUNT.
  mpr.setZero((float)ZERO_COUNTS);
  mpr.setCal(CAL_MMHG_PER_COUNT * (float)(mpr.maxCounts() - mpr.minCounts()) / P_MAX);

  mpr.start(READ_INTERVAL_US);
}

void loop() {
  mpr.update();                        // driver: conversions, error handling, recovery. Only good readings are returned.

  MprSample s;
  while (mpr.pop(s)) {
    if (avg_valid) { avg += AVG_ALPHA * ((float)s.counts - avg); }
    else           { avg = (float)s.counts; avg_valid = true; }
    Serial.printf("%.3f mmHg %.3f counts\n", mpr.toPressure(s), avg);
  }

  delay(1);                            // let other tasks run
}
