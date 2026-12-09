// Spirometer flow sensor bench test for the Adafruit Feather ESP32-S3.
// Open USB Serial at 115200. Send 1 for power only and r to start readings.

#include <Arduino.h>
#include <SensirionI2CSfm3300D.h>
#include <Wire.h>

constexpr int kBoostEnablePin = 6; // Feather D6
constexpr uint32_t kI2cClockHz = 400000;
constexpr uint32_t kPollIntervalUs = 500;
constexpr uint32_t kPlotIntervalUs = 50000;
constexpr uint32_t kReportIntervalUs = 1000000;

SensirionI2CSfm3300D flowSensor;
bool busReady = false;
bool sensorReady = false;
bool flowPowerEnabled = false;
uint32_t lastPollUs = 0;
uint32_t lastPlotUs = 0;
uint32_t lastReportUs = 0;
uint32_t goodReads = 0;
uint32_t readErrors = 0;
uint32_t maxPollGapUs = 0;
uint16_t lastReadError = 0;

void printHelp()
{
    Serial.printf("D6 flow supply %s. Send 1 for power only, 0 for off, r to start readings, or ? for help.\n",
                  flowPowerEnabled ? "on" : "off");
}

void initializeSensor()
{
    if (!flowPowerEnabled)
    {
        Serial.println("Flow supply is off. Send 1 to power on, then r to start readings.");
        return;
    }
    if (!busReady)
    {
        busReady = Wire.begin(SDA, SCL, kI2cClockHz);
        if (!busReady)
        {
            Serial.println("I2C initialization failed. Send r to retry.");
            return;
        }
    }

    const uint16_t error = flowSensor.begin(Wire);
    sensorReady = error == 0;
    if (!sensorReady)
    {
        char message[64];
        errorToString(error, message, sizeof(message));
        Serial.printf("SFM3300-D initialization failed (0x%04x): %s. Send r to retry.\n",
                      error, message);
        return;
    }

    Serial.println("SFM3300-D at 0x40, I2C 400 kHz, poll interval 500 us");
    Serial.println("sample,time_us,flow_slm");
    Serial.println("stats,window_us,good_reads,read_errors,max_poll_gap_us,last_error");
    lastPollUs = lastPlotUs = lastReportUs = micros();
    goodReads = readErrors = maxPollGapUs = lastReadError = 0;
}

void setup()
{
    Serial.begin(115200);
    pinMode(kBoostEnablePin, OUTPUT);
    digitalWrite(kBoostEnablePin, LOW);
    printHelp();
}

void loop()
{
    switch (Serial.read())
    {
        case '1':
            if (!flowPowerEnabled)
            {
                digitalWrite(kBoostEnablePin, HIGH);
                flowPowerEnabled = true;
                Serial.println("D6 flow supply on. Send r to start readings after connecting the sensor.");
            }
            break;
        case '0':
            sensorReady = false;
            digitalWrite(kBoostEnablePin, LOW);
            flowPowerEnabled = false;
            Serial.println("D6 flow supply off.");
            break;
        case 'r':
            initializeSensor();
            break;
        case '?':
            printHelp();
            break;
    }
    if (!sensorReady)
    {
        delay(1);
        return;
    }

    const uint32_t nowUs = micros();
    const uint32_t pollGapUs = nowUs - lastPollUs;
    if (pollGapUs < kPollIntervalUs)
    {
        return;
    }
    lastPollUs = nowUs;
    if (pollGapUs > maxPollGapUs)
    {
        maxPollGapUs = pollGapUs;
    }

    float flowSlm;
    const uint16_t error = flowSensor.readMeasurement(flowSlm);
    if (error)
    {
        ++readErrors;
        lastReadError = error;
    }
    else
    {
        ++goodReads;
        if (nowUs - lastPlotUs >= kPlotIntervalUs && Serial.availableForWrite() >= 40)
        {
            lastPlotUs = nowUs;
            Serial.printf("sample,%lu,%.3f\n", (unsigned long)nowUs, flowSlm);
        }
    }

    const uint32_t windowUs = nowUs - lastReportUs;
    if (windowUs >= kReportIntervalUs && Serial.availableForWrite() >= 64)
    {
        Serial.printf("stats,%lu,%lu,%lu,%lu,0x%04x\n",
                      (unsigned long)windowUs, (unsigned long)goodReads,
                      (unsigned long)readErrors, (unsigned long)maxPollGapUs, lastReadError);
        lastReportUs = nowUs;
        goodReads = readErrors = maxPollGapUs = lastReadError = 0;
    }
}
