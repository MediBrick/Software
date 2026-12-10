// Activity v2 BMI323 bench test for Feather ESP32-S3. Use USB Serial at 115200.
// The sketch starts in polling mode. Send ? for commands.
// Reads fresh accel/gyro pairs on the shared I2C bus and prints every fourth pair.

#include <UUtzinger_BMI323.h>
#include "../ActivityBrickV2Board.h"

namespace Board = ActivityBrickV2;
using namespace Board::Bmi323;

constexpr unsigned long kPollIntervalMs = 2;
constexpr unsigned long kReportIntervalMs = 1000;
constexpr unsigned long kPairTimeoutUs = 1000000UL / kSampleRateHz;
constexpr unsigned long kPrintEvery = 4;
UUtzinger_BMI323 imu;
bool busReady = false;
bool sensorReady = false;
bool useInterrupt = false;
bool streaming = true;
bool pairPending = false;
unsigned long pairTimeUs = 0;

struct InterruptSnapshot
{
    unsigned long count;
    unsigned long timeUs;
};

portMUX_TYPE interruptLock = portMUX_INITIALIZER_UNLOCKED;
volatile unsigned long interruptCount = 0;
volatile unsigned long interruptTimeUs = 0;
unsigned long servicedInterrupts = 0;
unsigned long missedPairs = 0;
unsigned long lastPollMs = 0;
unsigned long lastReportMs = 0;
unsigned long lastReportedSamples = 0;
unsigned long sampleCount = 0;
float sampleRateHz = 0;
unsigned long readErrors = 0;
int8_t lastReadError = BMI3_OK;

// Records the host timestamp and count for a gyro data-ready edge on INT1.
void ARDUINO_ISR_ATTR onGyroReady()
{
    const unsigned long nowUs = micros();
    portENTER_CRITICAL_ISR(&interruptLock);
    interruptTimeUs = nowUs;
    ++interruptCount;
    portEXIT_CRITICAL_ISR(&interruptLock);
}

// Copies the ISR count and timestamp together. This only reads RAM.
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
    if (status == BMI3_OK)
    {
        return true;
    }
    Serial.printf("%s failed (%d)\n", operation, status);
    return false;
}

void printSampleHeader()
{
    Serial.printf("record,%10s,%9s,%9s,%9s,%9s,%9s,%9s\n",
                  "time_us", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps");
}

// Starts or resets the sensor, applies the shared sampling profile,
// and checks the configuration readback before acquiring samples.
bool initializeSensor(bool reset)
{
    auto expected = UUtzinger_BMI323::defaultSampling();
    expected.accel.odr = expected.gyro.odr = kOdrSetting;
    expected.accel.range = kAccelRangeSetting;
    expected.gyro.range = kGyroRangeSetting;
    expected.accel.acc_mode = expected.gyro.gyr_mode = kModeSetting;
    expected.accel.avg_num = expected.gyro.avg_num = kAveragingSetting;

    const int8_t status = reset ? imu.reset() : imu.begin(Wire, kAddress);
    if (!checkSetup(reset ? "Reset BMI323" : "Initialize BMI323", status) ||
        !checkSetup("Configure sampling", imu.setSampling(expected)) ||
        !checkSetup("Configure INT1", imu.setDataReadyOutput(useInterrupt)))
    {
        return false;
    }

    UUtzinger_BMI323::Sampling settings{};
    if (!checkSetup("Read sampling settings", imu.getSampling(settings)))
    {
        return false;
    }
    if (settings.accel.odr != expected.accel.odr || settings.gyro.odr != expected.gyro.odr ||
        settings.accel.range != expected.accel.range || settings.gyro.range != expected.gyro.range ||
        settings.accel.acc_mode != expected.accel.acc_mode || settings.gyro.gyr_mode != expected.gyro.gyr_mode ||
        settings.accel.avg_num != expected.accel.avg_num || settings.gyro.avg_num != expected.gyro.avg_num)
    {
        Serial.println("Effective sampling settings differ from the board profile.");
        return false;
    }
    Serial.printf("BMI323 address=0x%02X chip_id=0x%02X rate=%u Hz accel=+/- %u g gyro=+/- %u dps low_power averaging=%ux\n",
                  kAddress, imu.chipId(), kSampleRateHz, kAccelRangeG, kGyroRangeDps, 1U << kAveragingSetting);
    if (streaming) printSampleHeader();
    return true;
}

// Reads a fresh accel/gyro pair and prints every fourth success.
// Returns false while either channel is still waiting for a new conversion.
bool captureSample(unsigned long eventTimeUs)
{
    UUtzinger_BMI323::Sample sample{};
    const int8_t status = imu.readSample(sample);
    if (status == UUtzinger_BMI323::kNoNewData)
    {
        return false;
    }
    if (status != BMI3_OK)
    {
        ++readErrors;
        lastReadError = status;
        return true;
    }

    ++sampleCount;
    if (streaming && sampleCount % kPrintEvery == 0)
    {
        Serial.printf("sample,%10lu,%9.4f,%9.4f,%9.4f,%9.3f,%9.3f,%9.3f\n",
                      eventTimeUs, sample.ax_g, sample.ay_g, sample.az_g,
                      sample.gx_dps, sample.gy_dps, sample.gz_dps);
    }
    return true;
}

void printHelp()
{
    Serial.println("Activity Brick v2 BMI323 test");
    Serial.println("  ?  Show this help");
    Serial.println("  i  Switch to interrupt acquisition using gyro data-ready on D5");
    Serial.println("  p  Switch to polling acquisition");
    Serial.println("  z  Toggle sample and status streaming. Acquisition continues.");
    Serial.println("  s  Print one status line, including the latest measured rate");
    Serial.println("  r  Reset the BMI323 and reapply the board profile");
}

void printStatus()
{
    Serial.printf("status mode=%s samples=%lu rate=%.1f Hz edges=%lu missed_pairs=%lu errors=%lu last_error=%d\n",
                  useInterrupt ? "interrupt" : "polling", sampleCount, sampleRateHz,
                  snapshotInterrupt().count, missedPairs, readErrors, lastReadError);
}

// Handles commands from USB Serial.
// When switching to interrupt mode, attaches the handler before enabling INT1.
void handleCommand(int command)
{
    if (command == '?')
    {
        printHelp();
    }
    else if (command == 'z')
    {
        streaming = !streaming;
        Serial.printf("BMI323 streaming %s.\n", streaming ? "on" : "off");
        if (streaming && sensorReady) printSampleHeader();
    }
    else if (command == 's')
    {
        if (sensorReady) printStatus();
        else Serial.println("BMI323 unavailable.");
    }
    else if (command == 'r' && busReady)
    {
        pairPending = false;
        sensorReady = initializeSensor(true);
        servicedInterrupts = snapshotInterrupt().count;
    }
    else if (command == 'i')
    {
        if (!sensorReady)
        {
            Serial.println("BMI323 unavailable. Send r to retry sensor setup.");
            return;
        }
        if (useInterrupt)
        {
            Serial.printf("Interrupt mode already active on GPIO%u.\n", kDataReady);
            return;
        }
        servicedInterrupts = snapshotInterrupt().count;
        attachInterrupt(digitalPinToInterrupt(kDataReady), onGyroReady, RISING);
        useInterrupt = checkSetup("Map gyro data-ready to INT1", imu.setDataReadyOutput(true));
        if (useInterrupt)
        {
            Serial.printf("Interrupt mode on GPIO%u\n", kDataReady);
        }
        else
        {
            detachInterrupt(digitalPinToInterrupt(kDataReady));
            sensorReady = false;
        }
    }
    else if (command == 'p' && useInterrupt)
    {
        detachInterrupt(digitalPinToInterrupt(kDataReady));
        useInterrupt = false;
        pairPending = false;
        if (sensorReady)
        {
            sensorReady = checkSetup("Unmap gyro data-ready from INT1", imu.setDataReadyOutput(false));
        }
        Serial.println("Polling mode");
    }
}

// Runs each pass in interrupt mode. Only a new gyro edge or a pending
// accel/gyro pair can trigger an I2C read. Retries a pending pair for one sample period.
void serviceInterrupt()
{
    // A counter change means at least one gyro edge arrived since the last snapshot we serviced.
    const InterruptSnapshot snapshot = snapshotInterrupt();
    const unsigned long pendingEdges = snapshot.count - servicedInterrupts;
    if (pendingEdges > 0)
    {
        // Keep the newest timestamp. Any earlier edges or unfinished pair are superseded.
        missedPairs += pairPending ? pendingEdges : pendingEdges - 1;
        servicedInterrupts = snapshot.count;
        pairTimeUs = snapshot.timeUs;
        pairPending = true;
    }

    // The gyro can signal first. Retain the edge timestamp while the accel
    // finishes and abandon the pair after one nominal sample period.
    if (pairPending)
    {
        if (micros() - pairTimeUs >= kPairTimeoutUs)
        {
            ++missedPairs;
            pairPending = false;
        }
        else if (captureSample(pairTimeUs))
        {
            pairPending = false;
        }
    }
}

// Prints acquisition rate and cumulative interrupt, missed-pair, and error counts.
void report(unsigned long nowMs)
{
    const unsigned long elapsedMs = nowMs - lastReportMs;
    if (elapsedMs < kReportIntervalMs)
    {
        return;
    }

    sampleRateHz = (sampleCount - lastReportedSamples) * 1000.0 / elapsedMs;
    lastReportMs = nowMs;
    lastReportedSamples = sampleCount;
    if (streaming) printStatus();
}

// Starts USB Serial and the board's shared I2C bus, then configures the BMI323.
void setup()
{
    Serial.begin(115200);
    const unsigned long startMs = millis();
    while (!Serial && millis() - startMs < 2000)
    {
        delay(1);
    }
    printHelp();
    pinMode(kDataReady, INPUT);
    busReady = Wire.begin(Board::I2c::kSda, Board::I2c::kScl, Board::I2c::kClockHz);
    if (!busReady)
    {
        Serial.println("I2C initialization failed.");
        return;
    }
    sensorReady = initializeSensor(false);
    lastReportMs = millis();
}

// Handles commands and either services a pending interrupt or polls on schedule.
// Prints timing and errors once a second.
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
        serviceInterrupt();
    }
    else if (nowMs - lastPollMs >= kPollIntervalMs)
    {
        lastPollMs = nowMs;
        captureSample(micros());
    }
    report(nowMs);
    delay(1);
}
