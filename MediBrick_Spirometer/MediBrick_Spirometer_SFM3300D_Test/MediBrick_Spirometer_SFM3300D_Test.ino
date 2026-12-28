// Spirometer flow sensor bench test for the Adafruit Feather ESP32-S3.
// Open USB Serial at 115200 with New Line. Send B1 for power only and r for readings.

#include <Arduino.h>
#include <Linereader.h>
#include <SensirionI2CSfm3300D.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>

constexpr auto kBoostEnablePin = GPIO_NUM_12; // Feather D12, active high
constexpr auto kWakeButtonPin = GPIO_NUM_9;  // Feather D9, active low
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
LineReader<16> commandReader;

void printPowerStatus()
{
    Serial.printf("SFM3300-D 5 V boost (D12): %s\n",
                  flowPowerEnabled ? "on" : "off");
    Serial.printf("D9 button %s. I2C %s.\n",
                  digitalRead(kWakeButtonPin) == LOW ? "pressed" : "released",
                  busReady ? "started" : "idle");
}

void printHelp()
{
    printPowerStatus();
    Serial.println("B   Show boost, button, and I2C status");
    Serial.println("B1  Turn on the SFM3300-D 5 V boost");
    Serial.println("B0  Stop readings and turn off the 5 V boost");
    Serial.println("r   Start I2C flow readings with the boost on");
    Serial.println("?   Show this menu");
}

void initializeSensor()
{
    if (!flowPowerEnabled)
    {
        Serial.println("Flow supply is off. Send B1 to power on, then r to start readings.");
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
    gpio_set_level(kBoostEnablePin, 0);
    rtc_gpio_hold_dis(kBoostEnablePin);
    rtc_gpio_deinit(kBoostEnablePin);
    pinMode(kBoostEnablePin, OUTPUT);
    digitalWrite(kBoostEnablePin, LOW);
    rtc_gpio_deinit(kWakeButtonPin);
    pinMode(kWakeButtonPin, INPUT_PULLUP);
    Serial.begin(115200);
    printHelp();
}

void serviceCommand()
{
    char command[16];
    const auto result = commandReader.pollResult(Serial, command, sizeof(command));
    if (result == LineReader<16>::Result::Pending) return;
    if (result == LineReader<16>::Result::Rejected)
    {
        Serial.println("Invalid command. Send ? for help.");
        return;
    }
    if (strcmp(command, "B1") == 0 || strcmp(command, "1") == 0)
    {
        digitalWrite(kBoostEnablePin, HIGH);
        flowPowerEnabled = true;
        printPowerStatus();
    }
    else if (strcmp(command, "B0") == 0 || strcmp(command, "0") == 0)
    {
        sensorReady = false;
        if (busReady)
        {
            Wire.end();
            busReady = false;
        }
        digitalWrite(kBoostEnablePin, LOW);
        flowPowerEnabled = false;
        printPowerStatus();
    }
    else if (strcmp(command, "B") == 0) printPowerStatus();
    else if (strcmp(command, "r") == 0) initializeSensor();
    else if (strcmp(command, "?") == 0) printHelp();
    else if (command[0] != '\0') Serial.println("Unknown command. Send ? for help.");
}

void loop()
{
    serviceCommand();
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
