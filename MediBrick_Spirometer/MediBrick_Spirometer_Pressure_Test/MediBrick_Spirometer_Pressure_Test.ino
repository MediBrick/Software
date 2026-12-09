// Spirometer pressure sensor bench test for the Adafruit Feather ESP32-S3.
// Open USB Serial at 115200. Send ? for commands.

#include <Arduino.h>
#include <UUtzinger_ELVH.h>
#include <Wire.h>

constexpr int kBoostEnablePin = A5;
constexpr uint32_t kI2cClockHz = 100000;
constexpr uint32_t kSampleIntervalMs = 100;
constexpr uint32_t kReportIntervalMs = 1000;

constexpr char kPartNumber[] = "ELVH-M100D-HRND-I-N2A4";
constexpr UUtzinger_ELVH::Configuration kPressureConfig{
    0x28, -100.0f, 100.0f, UUtzinger_ELVH::TransferFunction::A
};

UUtzinger_ELVH pressureSensor;
bool busReady = false;
bool sensorReady = false;
uint32_t lastSampleMs = 0;
uint32_t lastReportMs = 0;
uint32_t goodReads = 0;
uint32_t staleReads = 0;
uint32_t readErrors = 0;
int8_t lastError = UUtzinger_ELVH::kOk;

void printHelp()
{
    Serial.printf("%s (3.3 V pressure socket)\n", kPartNumber);
    Serial.println("r  Repeat sensor initialization");
    Serial.println("?  Show sensor and commands");
}

void initializeSensor()
{
    sensorReady = false;
    Serial.printf("ELVH %s at 0x%02X, range %.0f to %.0f mbar\n",
                  kPartNumber, static_cast<unsigned>(kPressureConfig.address),
                  kPressureConfig.pressureMin, kPressureConfig.pressureMax);

    if (!busReady)
    {
        busReady = Wire.begin(SDA, SCL, kI2cClockHz);
        if (!busReady)
        {
            Serial.println("I2C setup failed. Send r to retry.");
            return;
        }
    }

    const int8_t status = pressureSensor.begin(Wire, kPressureConfig);
    if (status != UUtzinger_ELVH::kOk)
    {
        Serial.printf("ELVH setup failed (%d). Check the socket, power and address. Send r to retry.\n", status);
        return;
    }

    sensorReady = true;
    lastSampleMs = lastReportMs = millis();
    goodReads = staleReads = readErrors = 0;
    lastError = UUtzinger_ELVH::kOk;
    Serial.println("sample,time_ms,pressure_mbar,sensor_temp_c,pressure_counts,temperature_counts");
    Serial.println("stats,window_ms,good_reads,stale_reads,read_errors,last_error");
}

void setup()
{
    Serial.begin(115200);
    // Power the high side of the PCB's I2C level shifter. The ELVH uses the 3.3 V socket.
    pinMode(kBoostEnablePin, OUTPUT);
    digitalWrite(kBoostEnablePin, HIGH);
    delay(100); // Allow the boost rail and pressure sensor to settle.

    printHelp();
    initializeSensor();
}

void loop()
{
    switch (Serial.read())
    {
        case 'r':
            initializeSensor();
            break;
        case '?':
            printHelp();
            break;
    }

    if (!sensorReady)
    {
        delay(10);
        return;
    }

    const uint32_t nowMs = millis();
    if (nowMs - lastSampleMs < kSampleIntervalMs)
    {
        delay(1);
        return;
    }
    lastSampleMs = nowMs;

    UUtzinger_ELVH::Sample sample{};
    const int8_t status = pressureSensor.readSample(sample);
    if (status == UUtzinger_ELVH::kOk)
    {
        ++goodReads;
        if (Serial.availableForWrite() >= 64)
        {
            Serial.printf("sample,%lu,%.3f,%.2f,%u,%u\n",
                          static_cast<unsigned long>(nowMs), sample.pressure, sample.temperature_C,
                          static_cast<unsigned>(sample.pressureCounts),
                          static_cast<unsigned>(sample.temperatureCounts));
        }
    }
    else if (status == UUtzinger_ELVH::kNoNewData)
    {
        ++staleReads;
    }
    else
    {
        ++readErrors;
        lastError = status;
    }

    const uint32_t windowMs = nowMs - lastReportMs;
    if (windowMs >= kReportIntervalMs && Serial.availableForWrite() >= 64)
    {
        Serial.printf("stats,%lu,%lu,%lu,%lu,%d\n",
                      static_cast<unsigned long>(windowMs), static_cast<unsigned long>(goodReads),
                      static_cast<unsigned long>(staleReads), static_cast<unsigned long>(readErrors),
                      lastError);
        lastReportMs = nowMs;
        goodReads = staleReads = readErrors = 0;
        lastError = UUtzinger_ELVH::kOk;
    }
}
