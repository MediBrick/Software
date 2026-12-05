#include <math.h>
#include <UUtzinger_BMM350.h>
#include "../ActivityBrickV2Board.h"

// USB Serial at 115200. Commands: p polling, i interrupt, r reset.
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

void ARDUINO_ISR_ATTR onDataReady()
{
    const unsigned long nowUs = micros();
    portENTER_CRITICAL_ISR(&interruptLock);
    interruptTimeUs = nowUs;
    ++interruptCount;
    portEXIT_CRITICAL_ISR(&interruptLock);
}

InterruptSnapshot snapshotInterrupt()
{
    portENTER_CRITICAL(&interruptLock);
    const InterruptSnapshot snapshot{interruptCount, interruptTimeUs};
    portEXIT_CRITICAL(&interruptLock);
    return snapshot;
}

bool checkSetup(const char* operation, int8_t status)
{
    if (status == BMM350_OK)
    {
        return true;
    }
    Serial.printf("%s failed (%d)\n", operation, status);
    return false;
}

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
        const InterruptSnapshot snapshot = snapshotInterrupt();
        const unsigned long pending = snapshot.count - servicedInterrupts;
        if (pending > 0)
        {
            coalescedEdges += pending - 1;
            servicedInterrupts = snapshot.count;
            captureSample(snapshot.timeUs);
        }
    }
    else if (nowMs - lastPollMs >= kPollIntervalMs)
    {
        lastPollMs = nowMs;
        captureSample(micros());
    }
    report(nowMs);
    delay(1);
}
