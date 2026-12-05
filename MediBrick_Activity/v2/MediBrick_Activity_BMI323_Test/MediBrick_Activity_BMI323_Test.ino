#include <UUtzinger_BMI323.h>
#include "../ActivityBrickV2Board.h"

// USB Serial at 115200. Commands: p polling, i interrupt, r reset.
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
unsigned long readErrors = 0;
int8_t lastReadError = BMI3_OK;

void ARDUINO_ISR_ATTR onGyroReady()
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
    if (status == BMI3_OK)
    {
        return true;
    }
    Serial.printf("%s failed (%d)\n", operation, status);
    return false;
}

bool initializeSensor(bool reset)
{
    const int8_t status = reset ? imu.reset() : imu.begin(Wire, kAddress);
    if (!checkSetup(reset ? "Reset BMI323" : "Initialize BMI323", status) ||
        !checkSetup("Configure sampling", imu.setSampling(kOdrSetting, kAccelRangeSetting, kGyroRangeSetting)) ||
        !checkSetup("Configure INT1", imu.setDataReadyOutput(useInterrupt)))
    {
        return false;
    }

    UUtzinger_BMI323::Sampling settings{};
    if (!checkSetup("Read sampling settings", imu.getSampling(settings)))
    {
        return false;
    }
    if (settings.accel.odr != kOdrSetting || settings.gyro.odr != kOdrSetting ||
        settings.accel.range != kAccelRangeSetting || settings.gyro.range != kGyroRangeSetting ||
        settings.accel.bwp != BMI3_ACC_BW_ODR_QUARTER || settings.gyro.bwp != BMI3_GYR_BW_ODR_QUARTER ||
        settings.accel.acc_mode != BMI3_ACC_MODE_NORMAL || settings.gyro.gyr_mode != BMI3_GYR_MODE_NORMAL)
    {
        Serial.println("Effective sampling settings differ from the board profile.");
        return false;
    }
    Serial.printf("BMI323 address=0x%02X chip_id=0x%02X rate=%u Hz accel=+/- %u g gyro=+/- %u dps filter=ODR/4\n",
                  kAddress, imu.chipId(), kSampleRateHz, kAccelRangeG, kGyroRangeDps);
    Serial.println("record,time_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps");
    return true;
}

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
    if (sampleCount % kPrintEvery == 0)
    {
        Serial.printf("sample,%lu,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f\n",
                      eventTimeUs, sample.ax_g, sample.ay_g, sample.az_g,
                      sample.gx_dps, sample.gy_dps, sample.gz_dps);
    }
    return true;
}

void handleCommand(int command)
{
    if (command == 'r' && busReady)
    {
        pairPending = false;
        sensorReady = initializeSensor(true);
        servicedInterrupts = snapshotInterrupt().count;
    }
    else if (command == 'i' && sensorReady && !useInterrupt)
    {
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

void serviceInterrupt()
{
    const InterruptSnapshot snapshot = snapshotInterrupt();
    const unsigned long pendingEdges = snapshot.count - servicedInterrupts;
    if (pendingEdges > 0)
    {
        missedPairs += pairPending ? pendingEdges : pendingEdges - 1;
        servicedInterrupts = snapshot.count;
        pairTimeUs = snapshot.timeUs;
        pairPending = true;
    }

    // Gyro data-ready can arrive first. Keep the event pending while the
    // accelerometer finishes and abandon it after one nominal sample period.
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

void report(unsigned long nowMs)
{
    const unsigned long elapsedMs = nowMs - lastReportMs;
    if (elapsedMs < kReportIntervalMs)
    {
        return;
    }

    Serial.printf("status mode=%s samples=%lu rate=%.1f Hz edges=%lu missed_pairs=%lu errors=%lu last_error=%d\n",
                  useInterrupt ? "interrupt" : "polling", sampleCount,
                  (sampleCount - lastReportedSamples) * 1000.0 / elapsedMs,
                  snapshotInterrupt().count, missedPairs, readErrors, lastReadError);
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
    Serial.println("Activity Brick v2 BMI323 test. Send p for polling, i for interrupt, or r to reset.");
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
