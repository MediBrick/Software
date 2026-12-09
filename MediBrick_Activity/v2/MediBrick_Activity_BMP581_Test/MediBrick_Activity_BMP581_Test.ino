// Activity v2 BMP581 bench test for Feather ESP32-S3. Use USB Serial at 115200.
// Send i to acquire from the pulsed data-ready interrupt on D9 or p to poll.
// The first successful sample establishes the pressure baseline. A once-per-second
// report shows pressure, change from baseline, die temperature, and sample timing.

#include <Wire.h>
#include <SparkFun_BMP581_Arduino_Library.h>
#include "../ActivityBrickV2Board.h"

namespace Board = ActivityBrickV2;
using namespace Board::Bmp581;
constexpr unsigned long kPollIntervalMs = 5;
constexpr unsigned long kReportIntervalMs = 1000;

BMP581 barometer;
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
unsigned long missedInterrupts = 0;
unsigned long lastPollMs = 0;
unsigned long lastReportMs = 0;
unsigned long lastReportedSamples = 0;
unsigned long sampleCount = 0;
unsigned long readErrors = 0;
int8_t lastReadError = BMP5_OK;

bmp5_sensor_data sample{};
unsigned long sampleTimeUs = 0;
float baselinePressurePa = 0;

// Records the host timestamp and count for a BMP581 data-ready pulse.
void ARDUINO_ISR_ATTR onDataReady()
{
    const unsigned long nowUs = micros();
    portENTER_CRITICAL_ISR(&interruptLock);
    interruptTimeUs = nowUs;
    ++interruptCount;
    portEXIT_CRITICAL_ISR(&interruptLock);
}

// Copies the ISR count and timestamp together without accessing I2C.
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
    if (status == BMP5_OK)
    {
        return true;
    }
    Serial.printf("%s failed (%d)\n", operation, status);
    return false;
}

// Checks the board's expected chip ID. Applies oversampling, ODR, and
// interrupt settings in standby, then checks the effective settings in normal mode.
bool initializeBarometer()
{
    // Log and check the board's expected chip ID before the driver resets the device.
    Wire.beginTransmission(kAddress);
    Wire.write(BMP5_REG_CHIP_ID);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kAddress, size_t{1}) != 1)
    {
        return checkSetup("Read BMP581 chip ID", BMP5_E_COM_FAIL);
    }
    const int chipId = Wire.read();
    if (chipId < 0)
    {
        return checkSetup("Read BMP581 chip ID", BMP5_E_COM_FAIL);
    }
    Serial.printf("BMP581 address=0x%02X chip_id=0x%02X\n", kAddress, static_cast<unsigned>(chipId));
    if (chipId != BMP5_CHIP_ID_PRIM)
    {
        return checkSetup("Verify BMP581 chip ID (expected 0x50)", BMP5_E_INVALID_CHIP_ID);
    }

    bmp5_osr_odr_press_config oversampling{};
    oversampling.osr_t = kTemperatureOsrSetting;
    oversampling.osr_p = kPressureOsrSetting;

    bmp5_iir_config filter{};
    filter.set_iir_t = BMP5_IIR_FILTER_BYPASS;
    filter.set_iir_p = BMP5_IIR_FILTER_BYPASS;

    // Enable the sensor's data-ready source for both modes. Only interrupt mode
    // attaches the Feather GPIO handler. Polling reads the same status bit.
    BMP581_InterruptConfig interrupt{};
    interrupt.enable = BMP5_INTR_ENABLE;
    interrupt.drive = BMP5_INTR_PUSH_PULL;
    interrupt.polarity = BMP5_ACTIVE_HIGH;
    interrupt.mode = BMP5_PULSED;
    interrupt.sources.drdy_en = BMP5_ENABLE;

    if (!checkSetup("Initialize sensor", barometer.beginI2C(kAddress, Wire)) ||
        !checkSetup("Enter standby", barometer.setMode(BMP5_POWERMODE_STANDBY)) ||
        !checkSetup("Set ODR", barometer.setODRFrequency(kOdrSetting)) ||
        !checkSetup("Set oversampling", barometer.setOSRMultipliers(&oversampling)) ||
        !checkSetup("Bypass IIR", barometer.setFilterConfig(&filter)) ||
        !checkSetup("Configure data-ready", barometer.setInterruptConfig(&interrupt)) ||
        !checkSetup("Enter normal mode", barometer.setMode(BMP5_POWERMODE_NORMAL)))
    {
        return false;
    }

    // Give the sensor time to apply the settings and complete a conversion.
    delay(2000UL / kSampleRateHz);
    bmp5_osr_odr_eff effective{};
    if (!checkSetup("Read effective oversampling", barometer.getOSREffective(&effective)))
    {
        return false;
    }
    Serial.printf("Normal mode: requested %u Hz, effective OSR pressure=%ux temperature=%ux, ODR valid=%s\n",
                  kSampleRateHz, 1U << effective.osr_p_eff, 1U << effective.osr_t_eff,
                  effective.odr_is_valid ? "yes" : "no");
    if (!effective.odr_is_valid ||
        effective.osr_p_eff != oversampling.osr_p ||
        effective.osr_t_eff != oversampling.osr_t)
    {
        Serial.println("Effective settings differ from the requested bring-up settings.");
        return false;
    }

    return true;
}

// Checks the sensor's data-ready status before reading pressure and temperature.
// Uses the edge time in interrupt mode and host read time in polling mode.
void readWhenReady(unsigned long edgeTimeUs)
{
    uint8_t status = 0;
    int8_t result = barometer.getInterruptStatus(&status);
    if (result == BMP5_OK && !(status & BMP5_INT_ASSERTED_DRDY))
    {
        return;
    }

    const unsigned long timeUs = useInterrupt ? edgeTimeUs : micros();
    if (result == BMP5_OK)
    {
        result = barometer.getSensorData(&sample);
    }
    if (result != BMP5_OK)
    {
        ++readErrors;
        lastReadError = result;
        return;
    }

    sampleTimeUs = timeUs;
    if (sampleCount == 0)
    {
        // Use the first successful pressure reading as the reference for delta.
        baselinePressurePa = sample.pressure;
    }
    ++sampleCount;
}

// Switches between polling and interrupts by attaching or detaching the GPIO handler.
// The sensor continues to generate data-ready status in both modes.
void handleModeCommand()
{
    const int command = Serial.read();
    if (command == 'i' && !useInterrupt)
    {
        servicedInterrupts = snapshotInterrupt().count;
        attachInterrupt(digitalPinToInterrupt(kDataReady), onDataReady, RISING);
        useInterrupt = true;
        Serial.printf("Interrupt mode on GPIO%u\n", kDataReady);
    }
    else if (command == 'p' && useInterrupt)
    {
        detachInterrupt(digitalPinToInterrupt(kDataReady));
        useInterrupt = false;
        Serial.println("Polling mode");
    }
}

// Reports the measured rate and cumulative interrupt and error counts.
// Includes pressure, change from baseline, and die temperature if a fresh sample arrived.
void printReport(unsigned long nowMs)
{
    const unsigned long elapsedMs = nowMs - lastReportMs;
    if (elapsedMs < kReportIntervalMs)
    {
        return;
    }

    const unsigned long freshSamples = sampleCount - lastReportedSamples;
    Serial.printf("%s samples=%lu rate=%.1f Hz edges=%lu missed_edges=%lu errors=%lu last_error=%d",
                  useInterrupt ? "interrupt" : "polling", sampleCount,
                  freshSamples * 1000.0 / elapsedMs, snapshotInterrupt().count,
                  missedInterrupts, readErrors, lastReadError);
    if (freshSamples > 0)
    {
        Serial.printf(" t_us=%lu pressure=%.2f Pa delta=%.2f Pa die_temp=%.2f C\n",
                      sampleTimeUs, sample.pressure, sample.pressure - baselinePressurePa,
                      sample.temperature);
    }
    else
    {
        Serial.println(" (no fresh sample)");
    }
    lastReportMs = nowMs;
    lastReportedSamples = sampleCount;
}

// Starts USB Serial and the shared I2C bus, then configures the barometer.
void setup()
{
    Serial.begin(115200);
    const unsigned long startMs = millis();
    while (!Serial && millis() - startMs < 2000)
    {
        delay(1);
    }
    Serial.println("Activity Brick v2 BMP581 test. Send p for polling or i for interrupt.");
    pinMode(kDataReady, INPUT);
    if (!Wire.begin(Board::I2c::kSda, Board::I2c::kScl, Board::I2c::kClockHz))
    {
        Serial.println("I2C initialization failed.");
        return;
    }
    sensorReady = initializeBarometer();
    lastReportMs = millis();
}

// Handles mode commands, reads after a new edge or at the polling interval,
// and reports the latest measurements once per second.
void loop()
{
    if (!sensorReady)
    {
        delay(1000);
        return;
    }

    handleModeCommand();
    const unsigned long nowMs = millis();
    if (useInterrupt)
    {
        // Copy the interrupt record first. I2C starts only when the edge count changes.
        const InterruptSnapshot snapshot = snapshotInterrupt();
        const unsigned long pending = snapshot.count - servicedInterrupts;
        if (pending > 0)
        {
            // The registers hold the latest measurement. Older edges count as missed.
            missedInterrupts += pending - 1;
            servicedInterrupts = snapshot.count;
            readWhenReady(snapshot.timeUs);
        }
    }
    else if (nowMs - lastPollMs >= kPollIntervalMs)
    {
        lastPollMs = nowMs;
        readWhenReady(0);
    }
    printReport(nowMs);
    delay(1);
}
