/**
 * MediBrick I2C scanner for the Adafruit Feather ESP32-S3.
 * Urs Utzinger, 2024
 *
 * Open USB Serial at 115200. Send s with a Spirometer Brick attached to
 * enable its 5 V boost on D6 and scan the flow sensor side of the bus.
 */

#include <Arduino.h>
#include <Ticker.h>
#include <Wire.h>

constexpr uint32_t kI2cClockHz = 100000;
constexpr uint16_t kI2cTimeoutMs = 50;
constexpr uint32_t kScanIntervalMs = 5000;
constexpr uint32_t kLedOnMs = 200;
constexpr uint32_t kLedCycleMs = 1000;
constexpr int kSpirometerBoostEnablePin = 6; // Feather D6

struct KnownDevice {
  uint8_t address;
  const char *name;
};

// Labels are based on address. Some MediBrick devices share the same address.
constexpr KnownDevice kKnownDevices[] = {
    {0x0B, "LC709203F battery gauge"},
    {0x10, "ES8388 audio codec"},
    {0x14, "BMM350 magnetometer (Activity v2)"},
    {0x15, "BMM350 magnetometer (alternate address)"},
    {0x18, "MPRLS pressure sensor"},
    {0x28, "ELVH pressure sensor (Spirometer)"},
    {0x36, "MAX1704x battery gauge"},
    {0x3C, "OLED display"},
    {0x40, "SFM3300-D flow sensor (Spirometer)"},
    {0x44, "SHT45 humidity and temperature sensor"},
    {0x46, "BMP581 pressure sensor (Activity v2)"},
    {0x47, "BMP581 pressure sensor (alternate address)"},
    {0x59, "SGP41 eVOC/eNOx sensor"},
    {0x62, "SCD41 CO2 sensor"},
    {0x68, "BMI323 IMU (Activity v2 address)"},
    {0x69, "SEN5x particulate matter sensor or BMI323 IMU (alternate address)"},
};

bool busReady = false;
uint32_t lastScanMs = 0;
Ticker statusLed;

void updateStatusLed() {
  static uint32_t elapsedMs = 0;
  elapsedMs = (elapsedMs + kLedOnMs) % kLedCycleMs;
  digitalWrite(LED_BUILTIN, elapsedMs < kLedOnMs ? HIGH : LOW);
}

const char *deviceName(uint8_t address) {
  for (const KnownDevice &device : kKnownDevices) {
    if (device.address == address) return device.name;
  }
  return "unknown device";
}

void scanBus() {
  if (!busReady) {
    busReady = Wire.begin(SDA, SCL, kI2cClockHz);
    if (!busReady) {
      Serial.println("I2C initialization failed.");
      return;
    }
    Wire.setTimeOut(kI2cTimeoutMs);
  }

  Serial.println("Scanning for I2C devices at 100 kHz ...");
  unsigned devices = 0;
  for (uint8_t address = 0x08; address <= 0x77; ++address) {
    // Probe the write address only. Leave sensor commands and data untouched.
    Wire.beginTransmission(address);
    const uint8_t error = Wire.endTransmission();
    if (error == 0) {
      Serial.printf("0x%02X  %s\n", static_cast<unsigned>(address), deviceName(address));
      ++devices;
    } else if (error != 2) {
      Serial.printf("I2C error %u at 0x%02X\n", static_cast<unsigned>(error), static_cast<unsigned>(address));
    }
    delay(5);
  }
  if (devices == 0) Serial.println("No I2C devices found.");
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  statusLed.attach_ms(kLedOnMs, updateStatusLed); // Keep blinking during I2C scans.
  Serial.begin(115200);
  delay(2000);
  Serial.println("MediBrick I2C scanner. Device names are based on address.");
  Serial.println("Send r to scan now or s to enable D6 boost and scan the Spirometer.");
  lastScanMs = millis() - kScanIntervalMs;
}

void loop() {
  const int command = Serial.read();
  if (command == 's') {
    pinMode(kSpirometerBoostEnablePin, OUTPUT);
    digitalWrite(kSpirometerBoostEnablePin, HIGH);
    delay(100); // Give the boost supply and SFM3300-D time to start.
    Serial.println("Spirometer 5 V boost enabled on D6.");
  }
  if (command == 'r' || command == 's' || millis() - lastScanMs >= kScanIntervalMs) {
    scanBus();
    lastScanMs = millis();
  }
  delay(10);
}
