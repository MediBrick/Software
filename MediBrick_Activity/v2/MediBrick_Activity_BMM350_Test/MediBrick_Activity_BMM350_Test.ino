// Activity v2 BMM350 bench test for Feather ESP32-S3. Use USB Serial at 115200.
// The sketch starts in polling mode. Send i for latched data-ready on D6,
// p to return to polling, or r to reinitialize the sensor with the board settings.
// Prints factory-compensated field and die temperature in native sensor axes.

#include <math.h>
#include <UUtzinger_BMM350.h>
#include "../ActivityBrickV2Board.h"

namespace Board = ActivityBrickV2;
using namespace Board::Bmm350;

constexpr unsigned long kPollIntervalMs = 5;
constexpr unsigned long kReportIntervalMs = 1000;
using Sample = UUtzinger_BMM350::Sample;
UUtzinger_BMM350 magnetometer;
bool busReady = false;
bool sensorReady = false;
bool useInterrupt = false;

struct InterruptSnapshot
{
    unsigned long count;
    unsigned long timeUs;
};

portMUX_TYPE interruptLock = portMUX_INITIALIZER_UNLOCKED;
volatile unsigned long interruptCount = 0;
volatile unsigned long interruptTimeUs = 0;
unsigned long servicedInterrupts = 0;
unsigned long coalescedEdges = 0;
unsigned long lastPollMs = 0;
unsigned long lastReportMs = 0;
unsigned long lastReportedSamples = 0;
unsigned long sampleCount = 0;
unsigned long readErrors = 0;
int8_t lastReadError = BMM350_OK;

// Records the host timestamp and count for a BMM350 data-ready edge.
void ARDUINO_ISR_ATTR onDataReady()
{
    const unsigned long nowUs = micros();
    portENTER_CRITICAL_ISR(&interruptLock);
    interruptTimeUs = nowUs;
    ++interruptCount;
    portEXIT_CRITICAL_ISR(&interruptLock);
}

// Copies the ISR count and timestamp together without accessing the sensor.
InterruptSnapshot snapshotInterrupt()
{
    portENTER_CRITICAL(&interruptLock);
    const InterruptSnapshot snapshot{interruptCount, interruptTimeUs};
    portEXIT_CRITICAL(&interruptLock);
    return snapshot;
}

// Returns whether a setup operation succeeded and prints its error code on failure.
bool checkSetup(const char* operation, int8_t status)
{
    if (status == BMM350_OK)
    {
        return true;
    }
    Serial.printf("%s failed (%d)\n", operation, status);
    return false;
}

// Initializes the magnetometer, sets the sampling rate and averaging,
// and checks the effective settings before accepting samples.
bool initializeSensor()
{
    const auto expectedRate = static_cast<bmm350_data_rates>(kOdrSetting);
    const auto expectedAveraging = static_cast<bmm350_performance_parameters>(kAveragingSetting);
    if (!checkSetup("Initialize BMM350", magnetometer.begin(Wire, kAddress)) ||
        !checkSetup("Configure sampling", magnetometer.setSampling(expectedRate, expectedAveraging)))
    {
        return false;
    }

    bmm350_data_rates rate{};
    bmm350_performance_parameters averaging{};
    if (!checkSetup("Read sampling settings", magnetometer.getSampling(rate, averaging)))
    {
        return false;
    }
    Serial.printf("BMM350 address=0x%02X chip_id=0x%02X requested_rate=%u Hz effective_ODR=0x%02X averaging=%ux\n",
                  kAddress, magnetometer.chipId(), kSampleRateHz, rate, 1U << averaging);
    if (rate != expectedRate || averaging != expectedAveraging)
    {
        Serial.println("Effective sampling settings differ from the board profile.");
        return false;
    }
    Serial.println("sample,time_us,x_uT,y_uT,z_uT,field_uT,die_temp_C");
    return true;
}

// Checks and acknowledges data-ready through the driver. On success,
// prints factory-compensated XYZ, field magnitude, and die temperature.
void captureSample(unsigned long eventTimeUs)
{
    Sample sample{};
    const int8_t status = magnetometer.readSample(sample);
    if (status == UUtzinger_BMM350::kNoNewData)
    {
        return;
    }
    if (status != BMM350_OK)
    {
        ++readErrors;
        lastReadError = status;
        return;
    }

    ++sampleCount;
    const float magnitude = sqrtf(sample.x_uT * sample.x_uT + sample.y_uT * sample.y_uT + sample.z_uT * sample.z_uT);
    Serial.printf("sample,%lu,%.3f,%.3f,%.3f,%.3f,%.2f\n",
                  eventTimeUs, sample.x_uT, sample.y_uT, sample.z_uT, magnitude, sample.temperature_C);
}

// Handles sensor reinitialization and switches between polling and the latched INT signal.
// In interrupt mode the GPIO callback is attached before the sensor output is enabled.
void handleCommand(int command)
{
    if (command == 'r' && busReady)
    {
        servicedInterrupts = snapshotInterrupt().count;
        sensorReady = initializeSensor();
    }
    else if (command == 'i' && sensorReady && !useInterrupt)
    {
        servicedInterrupts = snapshotInterrupt().count;
        attachInterrupt(digitalPinToInterrupt(kDataReady), onDataReady, RISING);
        useInterrupt = checkSetup("Map data-ready to INT", magnetometer.setDataReadyOutput(true));
        if (useInterrupt)
        {
            Serial.printf("Interrupt mode on GPIO%u\n", kDataReady);
        }
        else
        {
            detachInterrupt(digitalPinToInterrupt(kDataReady));
        }
    }
    else if (command == 'p' && useInterrupt)
    {
        detachInterrupt(digitalPinToInterrupt(kDataReady));
        useInterrupt = false;
        if (sensorReady)
        {
            checkSetup("Unmap data-ready from INT", magnetometer.setDataReadyOutput(false));
        }
        Serial.println("Polling mode");
    }
}

// Prints the measured sample rate, edge count, coalesced edges, and read errors.
void report(unsigned long nowMs)
{
    const unsigned long elapsedMs = nowMs - lastReportMs;
    if (elapsedMs < kReportIntervalMs)
    {
        return;
    }

    Serial.printf("status mode=%s samples=%lu rate=%.1f Hz edges=%lu coalesced_edges=%lu errors=%lu last_error=%d\n",
                  useInterrupt ? "interrupt" : "polling", sampleCount,
                  (sampleCount - lastReportedSamples) * 1000.0 / elapsedMs,
                  snapshotInterrupt().count, coalescedEdges, readErrors, lastReadError);
    lastReportMs = nowMs;
    lastReportedSamples = sampleCount;
}

// Starts USB Serial and the shared I2C bus, then configures the BMM350.
void setup()
{
    Serial.begin(115200);
    const unsigned long startMs = millis();
    while (!Serial && millis() - startMs < 2000)
    {
        delay(1);
    }
    Serial.println("Activity Brick v2 BMM350 test. Send p for polling, i for interrupt, or r to reset.");
    pinMode(kDataReady, INPUT);
    busReady = Wire.begin(Board::I2c::kSda, Board::I2c::kScl, Board::I2c::kClockHz);
    if (!busReady)
    {
        Serial.println("I2C initialization failed.");
        return;
    }
    sensorReady = initializeSensor();
    lastReportMs = millis();
}

// Handles commands and reads on a new interrupt edge or the polling schedule.
// In interrupt mode, several edges between loop passes trigger one read of the latest sample.
void loop()
{
    handleCommand(Serial.read());
    if (!sensorReady)
    {
        delay(5);
        return;
    }

    const unsigned long nowMs = millis();
    if (useInterrupt)
    {
        // Check the ISR record on every pass. Only a counter change starts an I2C read.
        const InterruptSnapshot snapshot = snapshotInterrupt();
        const unsigned long pending = snapshot.count - servicedInterrupts;
        if (pending > 0)
        {
            // The timestamp belongs to the newest edge. Count the earlier edges as coalesced.
            coalescedEdges += pending - 1;
            servicedInterrupts = snapshot.count;
            captureSample(snapshot.timeUs);
        }
    }
    else if (nowMs - lastPollMs >= kPollIntervalMs)
    {
        // Polling checks the same data-ready flag and uses host read time.
        lastPollMs = nowMs;
        captureSample(micros());
    }
    report(nowMs);
    delay(1);
}
