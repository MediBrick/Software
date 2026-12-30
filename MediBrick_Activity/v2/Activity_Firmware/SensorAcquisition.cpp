#include "SensorAcquisition.h"

#include <algorithm>
#include <cmath>
#include "../ActivityBrickV2Board.h"

namespace Board = ActivityBrickV2;

namespace {
int8_t suspendBmm350(TwoWire& wire)
{
    // The Arduino wrapper does not expose the Bosch PMU command.
    constexpr uint8_t address = Board::Bmm350::kAddress;
    wire.beginTransmission(address);
    wire.write(BMM350_REG_PMU_CMD);
    wire.write(BMM350_PMU_CMD_SUS);
    if (wire.endTransmission() != 0) return BMM350_E_COM_FAIL;
    delayMicroseconds(BMM350_GOTO_SUSPEND_DELAY);

    wire.beginTransmission(address);
    wire.write(BMM350_REG_PMU_CMD_STATUS_0);
    constexpr uint8_t length = BMM350_DUMMY_BYTES + 1;
    if (wire.endTransmission(false) != 0 || wire.requestFrom(address, length) != length)
        return BMM350_E_COM_FAIL;
    for (uint8_t i = 0; i < BMM350_DUMMY_BYTES; ++i) wire.read();
    const int status = wire.read();
    if (status < 0) return BMM350_E_COM_FAIL;
    constexpr uint8_t invalid = BMM350_PMU_CMD_BUSY_MSK | BMM350_PWR_MODE_IS_NORMAL_MSK |
                                BMM350_CMD_IS_ILLEGAL_MSK | BMM350_PMU_CMD_VALUE_MSK;
    return (status & invalid) == 0 ? BMM350_OK : BMM350_E_INVALID_CONFIG;
}
}

void SensorAcquisition::beginBarometer(TwoWire& wire, const BarometerSampling& sampling)
{
    if (barometerReady) return;
    baroSetupOperation = "I2C initialization";
    if (!startBus(wire))
    {
        baroSetupStatus = BMP5_E_COM_FAIL;
        return;
    }

    bmp5_osr_odr_press_config osr{};
    osr.osr_t = sampling.temperatureOsr;
    osr.osr_p = sampling.pressureOsr;
    bmp5_iir_config filter{};
    filter.set_iir_t = BMP5_IIR_FILTER_BYPASS;
    filter.set_iir_p = sampling.pressureIir;
    // Read the filtered pressure from the data registers when IIR is enabled.
    filter.shdw_set_iir_p = sampling.pressureIir != BMP5_IIR_FILTER_BYPASS ? BMP5_ENABLE : BMP5_DISABLE;
    BMP581_InterruptConfig interrupt{};
    interrupt.enable = BMP5_INTR_ENABLE;
    interrupt.drive = BMP5_INTR_PUSH_PULL;
    interrupt.polarity = BMP5_ACTIVE_HIGH;
    interrupt.mode = BMP5_PULSED;
    interrupt.sources.drdy_en = BMP5_ENABLE;

    const auto check = [this](const char* operation, int8_t status) {
        baroSetupStatus = status;
        baroSetupOperation = status == BMP5_OK ? nullptr : operation;
        return status == BMP5_OK;
    };
    if (!check("begin", barometer.beginI2C(Board::Bmp581::kAddress, wire))) return;
    barometerInitialized = true;
    if (!check("standby", barometer.setMode(BMP5_POWERMODE_STANDBY)) ||
        !check("set rate", barometer.setODRFrequency(sampling.odr)) ||
        !check("set oversampling", barometer.setOSRMultipliers(&osr)) ||
        !check("set filter", barometer.setFilterConfig(&filter)) ||
        !check("configure INT", barometer.setInterruptConfig(&interrupt)) ||
        !check("normal mode", barometer.setMode(BMP5_POWERMODE_NORMAL))) return;

    // Let the sensor complete a conversion before checking effective oversampling.
    delay(2000UL / sampling.rateHz);
    bmp5_osr_odr_eff effective{};
    if (check("read oversampling", barometer.getOSREffective(&effective)) &&
        (!effective.odr_is_valid || effective.osr_t_eff != osr.osr_t || effective.osr_p_eff != osr.osr_p))
    {
        check("verify rate/oversampling", BMP5_E_INVALID_SETTING);
    }
    if (baroSetupStatus != BMP5_OK)
    {
        barometer.setMode(BMP5_POWERMODE_STANDBY);
        return;
    }
    barometerPeriodUs = sampling.periodUs();
    stats_.maxBaroReadLatencyUs = 0;
    baroIrq.count = stats_.baroEdges;
    baroIrq.timeUs = 0;
    pinMode(Board::Bmp581::kDataReady, INPUT);
    attachInterruptArg(digitalPinToInterrupt(Board::Bmp581::kDataReady), onBarometerReady, this, RISING);
    barometerReady = true;
}

// Stop conversions and discard the cached pressure before changing modes.
void SensorAcquisition::stopBarometer()
{
    if (!barometerReady) return;
    detachInterrupt(digitalPinToInterrupt(Board::Bmp581::kDataReady));
    barometerReady = false;
    barometerValid = false;
    baroSetupStatus = barometer.setMode(BMP5_POWERMODE_STANDBY);
    baroSetupOperation = baroSetupStatus == BMP5_OK ? nullptr : "stop in standby";
}

bool SensorAcquisition::begin(TwoWire& wire, const SensorCalibration& calibration, const SensorSampling& config)
{
    if (isReady()) return true;
    setupOperation = nullptr;
    setupStatus = 0;
    calibration_ = calibration;
    imuPeriod = config.imuPeriodUs;
    magPeriod = config.magPeriodUs;
    maxMagAge = config.maxMagAgeUs;
    using Axis = UUtzinger_AxisMap::Axis;
    if (!imuToBody.set(static_cast<Axis>(Board::Bmi323::kForwardAxis), static_cast<Axis>(Board::Bmi323::kRightAxis)) ||
        !magToBody.set(static_cast<Axis>(Board::Bmm350::kForwardAxis), static_cast<Axis>(Board::Bmm350::kRightAxis)))
    {
        return setupFailure("sensor axis map");
    }
    if (!startBus(wire)) return setupFailure("I2C initialization", BMI3_E_COM_FAIL);
    imuReady = initializeImu(wire, config.imu);
    if (imuReady)
    {
        imuIrq.count = stats_.imuEdges;
        imuIrq.timeUs = 0;
        pinMode(Board::Bmi323::kDataReady, INPUT);
        attachInterruptArg(digitalPinToInterrupt(Board::Bmi323::kDataReady), onImuReady, this, RISING);
        imuReady = checkSetup("BMI323 enable INT1", imu.setDataReadyOutput(true));
        if (!imuReady) detachInterrupt(digitalPinToInterrupt(Board::Bmi323::kDataReady));
    }

    const char* imuFailure = setupOperation;
    const int8_t imuStatus = setupStatus;
    if (imuFailure) imuSetupError = {imuFailure, imuStatus};
    setupOperation = nullptr;
    setupStatus = 0;
    magReady = initializeMagnetometer(wire, config);
    if (magReady)
    {
        magIrq.count = stats_.magEdges;
        magIrq.timeUs = 0;
        pinMode(Board::Bmm350::kDataReady, INPUT);
        attachInterruptArg(digitalPinToInterrupt(Board::Bmm350::kDataReady), onMagReady, this, RISING);
        magReady = checkSetup("BMM350 enable INT", magnetometer.setDataReadyOutput(true));
        if (!magReady) detachInterrupt(digitalPinToInterrupt(Board::Bmm350::kDataReady));
    }
    if (setupOperation) magSetupError = {setupOperation, setupStatus};
    if (imuFailure) setupFailure(imuFailure, imuStatus);
    return isReady();
}

void SensorAcquisition::stop()
{
    if (imuReady)
    {
        detachInterrupt(digitalPinToInterrupt(Board::Bmi323::kDataReady));
        imu.setDataReadyOutput(false);
    }
    if (magReady)
    {
        detachInterrupt(digitalPinToInterrupt(Board::Bmm350::kDataReady));
        magnetometer.setDataReadyOutput(false);
    }
    imuReady = false;
    magReady = false;
    imuPending = false;
    magPending = false;
    latestMag = {};
    previousMag = {};
}

SensorAcquisition::SleepStatus SensorAcquisition::prepareForDeepSleep(TwoWire& wire)
{
    SleepStatus status;
    stop();
    // After an ordinary measurement stop, the sensor may still be sampling.
    if (imuInitialized)
    {
        const int8_t interruptStatus = imu.setDataReadyOutput(false);
        UUtzinger_BMI323::Sampling sampling{};
        status.imu = imu.getSampling(sampling);
        if (status.imu == BMI3_OK)
        {
            sampling.accel.acc_mode = BMI3_ACC_MODE_DISABLE;
            sampling.gyro.gyr_mode = BMI3_GYR_MODE_DISABLE;
            status.imu = imu.setSampling(sampling);
        }
        if (status.imu == BMI3_OK)
        {
            status.imu = imu.getSampling(sampling);
            if (status.imu == BMI3_OK && (sampling.accel.acc_mode != BMI3_ACC_MODE_DISABLE ||
                                         sampling.gyro.gyr_mode != BMI3_GYR_MODE_DISABLE))
                status.imu = BMI3_E_INVALID_INPUT;
        }
        if (status.imu == BMI3_OK) status.imu = interruptStatus;
    }
    if (magInitialized) {
        const int8_t interruptStatus = magnetometer.setDataReadyOutput(false);
        status.magnetometer = suspendBmm350(wire);
        if (status.magnetometer == BMM350_OK) status.magnetometer = interruptStatus;
    }

    if (barometerReady) detachInterrupt(digitalPinToInterrupt(Board::Bmp581::kDataReady));
    barometerReady = false;
    barometerValid = false;
    if (barometerInitialized)
    {
        BMP581_InterruptConfig interrupt{};
        interrupt.enable = BMP5_INTR_DISABLE;
        const int8_t interruptStatus = barometer.setInterruptConfig(&interrupt);
        status.barometer = barometer.setMode(BMP5_POWERMODE_DEEP_STANDBY);
        if (status.barometer == BMP5_OK)
        {
            bmp5_powermode mode{};
            status.barometer = barometer.getMode(&mode);
            if (status.barometer == BMP5_OK && mode != BMP5_POWERMODE_DEEP_STANDBY)
                status.barometer = BMP5_E_INVALID_POWERMODE;
        }
        if (status.barometer != BMP5_OK) barometer.setMode(BMP5_POWERMODE_STANDBY);
        else status.barometer = interruptStatus;
    }
    return status;
}

bool SensorAcquisition::service()
{
    if (magReady) serviceMagnetometer();
    return imuReady && serviceImu();
}

void SensorAcquisition::serviceBarometer()
{
    if (!barometerReady) return;
    if (barometerValid && micros() - latestBarometer.timestampUs > 2 * barometerPeriodUs)
    {
        barometerValid = false;
    }

    const ReadyEvent event = snapshot(baroIrq);
    const uint32_t newEdges = event.count - stats_.baroEdges;
    if (newEdges == 0) return;
    stats_.baroEdges = event.count;
    stats_.baroMissed += newEdges - 1;
    const uint32_t readLatencyUs = micros() - event.timeUs;
    if (readLatencyUs >= barometerPeriodUs)
    {
        ++stats_.baroMissed;
        return;
    }

    stats_.maxBaroReadLatencyUs = std::max(stats_.maxBaroReadLatencyUs, readLatencyUs);
    uint8_t status = 0;
    const char* operation = "read interrupt status";
    int8_t result = barometer.getInterruptStatus(&status);
    bmp5_sensor_data reading{};
    if (result == BMP5_OK)
    {
        if (!(status & BMP5_INT_ASSERTED_DRDY))
        {
            ++stats_.baroMissed;
            return;
        }
            operation = "read sensor data";
            result = barometer.getSensorData(&reading);
        if (result == BMP5_OK &&
            (!(reading.pressure > 0) || !std::isfinite(reading.pressure) || !std::isfinite(reading.temperature)))
        {
                operation = "validate pressure/temperature";
                result = BMP5_E_INVALID_SETTING;
        }
    }
    if (result != BMP5_OK)
    {
        ++stats_.baroErrors;
        stats_.lastBaroError = result;
        stats_.lastBaroErrorOperation = operation;
        return;
    }
    if (micros() - event.timeUs >= barometerPeriodUs || snapshot(baroIrq).count != event.count)
    {
        ++stats_.baroMissed;
        return;
    }

    latestBarometer = {event.timeUs, reading.pressure, reading.temperature};
    barometerValid = true;
    ++stats_.baroSamples;
}

const SensorAcquisition::BarometerSample* SensorAcquisition::recentBarometer() const
{
    return barometerValid && micros() - latestBarometer.timestampUs <= 2 * barometerPeriodUs
               ? &latestBarometer : nullptr;
}

int8_t SensorAcquisition::barometerSetupStatus() const
{ return baroSetupStatus; }

bool SensorAcquisition::isBarometerReady() const
{ return barometerReady; }

const char* SensorAcquisition::failedBarometerOperation() const
{ return baroSetupOperation; }

bool SensorAcquisition::isReady() const
{ return imuReady && magReady; }

const char* SensorAcquisition::failedOperation() const
{ return setupOperation; }

int8_t SensorAcquisition::failedStatus() const
{ return setupStatus; }

const SensorAcquisition::Stats& SensorAcquisition::stats() const
{ return stats_; }

const SensorAcquisition::ImuSample& SensorAcquisition::lastImuSample() const
{ return lastImuSample_; }

const UUtzinger_Fusion::MagneticSample* SensorAcquisition::magneticAt(uint32_t timeUs, FusionVector* nativeField) const
{
    // An IMU pair can finish after a newer mag sample is serviced. Keep the
    // previous mag sample so this pair can still use past magnetic feedback.
    // Unsigned subtraction handles micros() rollover and rejects future samples.
    if (latestMag.valid && timeUs - latestMag.sample.timestampUs <= maxMagAge)
    {
        if (nativeField) *nativeField = latestMag.nativeField;
        return &latestMag.sample;
    }
    if (previousMag.valid && timeUs - previousMag.sample.timestampUs <= maxMagAge)
    {
        if (nativeField) *nativeField = previousMag.nativeField;
        return &previousMag.sample;
    }
    return nullptr;
}

bool SensorAcquisition::startBus(TwoWire &wire)
{
    if (!busReady)
    {
        if (busClockHz == 0) busClockHz = Board::I2c::kClockHz;
        busReady = wire.begin(Board::I2c::kSda, Board::I2c::kScl, busClockHz);
    }
    return busReady;
}

bool SensorAcquisition::stopBus(TwoWire& wire)
{
    if (busReady && !wire.end()) {
        busClockConfirmed = false;
        return false;
    }
    busReady = false;
    return true;
}

bool SensorAcquisition::restartBus(TwoWire& wire, ReleasedBusLevels* released)
{
    const bool stopped = stopBus(wire);
    if (stopped && released)
    {
        // Sample the lines with the controller detached and weak pull-ups enabled.
        pinMode(Board::I2c::kSda, INPUT_PULLUP);
        pinMode(Board::I2c::kScl, INPUT_PULLUP);
        delayMicroseconds(100);
        *released = {true, digitalRead(Board::I2c::kSda) == HIGH, digitalRead(Board::I2c::kScl) == HIGH};
    }
    busClockConfirmed = stopped && startBus(wire);
    return busClockConfirmed;
}

bool SensorAcquisition::setBusClock(TwoWire& wire, uint32_t clockHz)
{
    if (clockHz == busClockHz && busClockConfirmed) return true;
    if (busReady && !wire.setClock(clockHz))
    {
        // Some controller backends can change state before reporting a failure.
        busClockConfirmed = wire.setClock(busClockHz);
        return false;
    }
    busClockHz = clockHz;
    busClockConfirmed = true;
    return true;
}

bool SensorAcquisition::isBusClockConfirmed() const
{ return busClockConfirmed; }

void SensorAcquisition::initializeDataReadyWake()
{
    dataReadySemaphore = xSemaphoreCreateBinaryStatic(&dataReadySemaphoreStorage);
}

void SensorAcquisition::setDataReadyWakeEnabled(bool enabled)
{
    enabled = enabled && dataReadySemaphore != nullptr;
    if (dataReadyWakeEnabled == enabled) return;
    portENTER_CRITICAL(&interruptLock);
    dataReadyWakeEnabled = enabled;
    portEXIT_CRITICAL(&interruptLock);
}

bool SensorAcquisition::waitForDataReady(TickType_t timeout)
{
    return dataReadySemaphore && xSemaphoreTake(dataReadySemaphore, timeout) == pdTRUE;
}

bool SensorAcquisition::hasPendingRead() const
{
    return imuPending || magPending;
}

void SensorAcquisition::resetReadLatency()
{
    stats_.maxImuReadLatencyUs = 0;
    stats_.maxMagReadLatencyUs = 0;
    stats_.maxBaroReadLatencyUs = 0;
}

// The foreground still owns all I2C transfers.
void ARDUINO_ISR_ATTR SensorAcquisition::onImuReady(void* context)
{
    auto& acquisition = *static_cast<SensorAcquisition*>(context);
    acquisition.recordEdge(acquisition.imuIrq);
}

void ARDUINO_ISR_ATTR SensorAcquisition::onMagReady(void* context)
{
    auto& acquisition = *static_cast<SensorAcquisition*>(context);
    acquisition.recordEdge(acquisition.magIrq);
}

void ARDUINO_ISR_ATTR SensorAcquisition::onBarometerReady(void* context)
{
    auto& acquisition = *static_cast<SensorAcquisition*>(context);
    acquisition.recordEdge(acquisition.baroIrq);
}

void ARDUINO_ISR_ATTR SensorAcquisition::recordEdge(volatile ReadyEvent& event)
{
    const uint32_t nowUs = micros();
    portENTER_CRITICAL_ISR(&interruptLock);
    event.timeUs = nowUs;
    event.count = event.count + 1;
    const bool wake = dataReadyWakeEnabled;
    portEXIT_CRITICAL_ISR(&interruptLock);
    if (wake)
    {
        BaseType_t higherPriorityTaskWoken = pdFALSE;
        xSemaphoreGiveFromISR(dataReadySemaphore, &higherPriorityTaskWoken);
        if (higherPriorityTaskWoken) portYIELD_FROM_ISR();
    }
}

// Retain the failed operation for diagnostics after the serial monitor attaches.
bool SensorAcquisition::setupFailure(const char* operation, int8_t status)
{
    setupOperation = operation;
    setupStatus = status;
    return false;
}

bool SensorAcquisition::checkSetup(const char* operation, int8_t status)
{
    return status == 0 || setupFailure(operation, status);
}

// Copies the ISR's count and timestamp together under the interrupt lock.
SensorAcquisition::ReadyEvent SensorAcquisition::snapshot(const volatile ReadyEvent& event)
{
    portENTER_CRITICAL(&interruptLock);
    const ReadyEvent copy{event.count, event.timeUs};
    portEXIT_CRITICAL(&interruptLock);
    return copy;
}

// Verify effective sensor settings before enabling their interrupts.
bool SensorAcquisition::initializeImu(TwoWire& wire, const UUtzinger_BMI323::Sampling& requested)
{
    UUtzinger_BMI323::Sampling effective{};
    if (!checkSetup("BMI323 begin", imu.begin(wire, Board::Bmi323::kAddress))) return false;
    imuInitialized = true;
    if (!checkSetup("BMI323 set sampling", imu.setSampling(requested)) ||
        !checkSetup("BMI323 read sampling", imu.getSampling(effective)))
    {
        return false;
    }
    if (effective.accel.odr != requested.accel.odr || effective.gyro.odr != requested.gyro.odr ||
        effective.accel.range != requested.accel.range || effective.gyro.range != requested.gyro.range ||
        effective.accel.acc_mode != requested.accel.acc_mode || effective.gyro.gyr_mode != requested.gyro.gyr_mode ||
        effective.accel.avg_num != requested.accel.avg_num || effective.gyro.avg_num != requested.gyro.avg_num ||
        effective.accel.bwp != requested.accel.bwp || effective.gyro.bwp != requested.gyro.bwp)
    {
        return setupFailure("BMI323 sampling readback differs from requested settings");
    }

    return true;
}

bool SensorAcquisition::initializeMagnetometer(TwoWire& wire, const SensorSampling& config)
{
    const auto expectedRate = config.magRate;
    const auto expectedAveraging = config.magAverage;
    bmm350_data_rates rate{};
    bmm350_performance_parameters averaging{};
    if (!checkSetup("BMM350 begin", magnetometer.begin(wire, Board::Bmm350::kAddress))) return false;
    magInitialized = true;
    if (!checkSetup("BMM350 set sampling", magnetometer.setSampling(expectedRate, expectedAveraging)) ||
        !checkSetup("BMM350 read sampling", magnetometer.getSampling(rate, averaging)))
    {
        return false;
    }
    if (rate != expectedRate || averaging != expectedAveraging)
    {
        return setupFailure("BMM350 sampling readback differs from requested settings");
    }

    return true;
}

// Checks the BMM350 interrupt record on every pass through loop().
// Reads I2C after a new edge or when retrying a pending latched interrupt.
// Keeps the two newest calibrated fields so an older IMU pair can use the right timestamp.
void SensorAcquisition::serviceMagnetometer()
{
    // Copy the ISR's count and timestamp together. A counter change means
    // at least one edge arrived since the last one we took for processing.
    const ReadyEvent event = snapshot(magIrq);
    const uint32_t newEdges = event.count - stats_.magEdges;
    const uint32_t nowUs = micros();
    // Expire cached readings even when the sensor stops interrupting.
    if (latestMag.valid && nowUs - latestMag.sample.timestampUs > maxMagAge + imuPeriod)
    {
        latestMag.valid = false;
    }
    if (previousMag.valid && nowUs - previousMag.sample.timestampUs > maxMagAge + imuPeriod)
    {
        previousMag.valid = false;
    }
    if (newEdges != 0)
    {
        // Only the newest edge has a timestamp. Count earlier edges and any
        // pending event that this new one replaces as missed.
        stats_.magMissed += magPending ? newEdges : newEdges - 1;
        stats_.magEdges = event.count;
        magTimeUs = event.timeUs;
        magPending = true;
        stats_.maxMagReadLatencyUs = std::max(stats_.maxMagReadLatencyUs, nowUs - magTimeUs);
    }
    else if (!magPending || nowUs - magLastAttemptUs < kMagRetryIntervalUs)
    {
        return;
    }

    // Read the sample in loop(). The driver's status read acknowledges INT.
    magLastAttemptUs = nowUs;
    UUtzinger_BMM350::Sample sample{};
    const int8_t status = magnetometer.readSample(sample);
    // A failure before the status read can leave INT latched. Retry that
    // same interrupt while the pin is high. After acknowledge, wait for a new edge.
    magPending = status != BMM350_OK && digitalRead(Board::Bmm350::kDataReady) == HIGH;
    if (status != BMM350_OK)
    {
        if (status != UUtzinger_BMM350::kNoNewData)
        {
            ++stats_.magErrors;
            stats_.lastMagError = status;
        }
        return;
    }
    // An overdue read may have returned a newer conversion than the captured edge.
    if (micros() - magTimeUs >= magPeriod || snapshot(magIrq).count != stats_.magEdges)
    {
        ++stats_.magMissed;
        return;
    }

    // Apply native correction, nominal mount, and residual magnetic alignment.
    const FusionVector nativeField{{sample.x_uT, sample.y_uT, sample.z_uT}};
    previousMag = latestMag;
    latestMag.sample = {calibration_.magCalibration.apply(nativeField, magToBody), magTimeUs};
    latestMag.nativeField = nativeField;
    latestMag.valid = true;
    ++stats_.magSamples;
}

// Checks the BMI323 interrupt record on every pass through loop().
// A gyro edge starts a pending read. If accel data is still on its way,
// later passes retry until both channels are ready or one sample period expires.
// Saves the paired sample with the gyro edge timestamp for the foreground consumer.
bool SensorAcquisition::serviceImu()
{
    // As for the magnetometer, copy the ISR record and compare counters.
    // Snapshotting the interrupt record does not access the I2C bus.
    const ReadyEvent event = snapshot(imuIrq);
    const uint32_t newEdges = event.count - stats_.imuEdges;
    if (newEdges != 0)
    {
        // The driver reads the live data registers. An unserviced edge
        // superseded by a newer edge cannot be recovered as a separate pair.
        stats_.imuMissed += imuPending ? newEdges : newEdges - 1;
        stats_.imuEdges = event.count;
        imuTimeUs = event.timeUs;
        imuPending = true;
    }
    if (!imuPending)
    {
        return false;
    }
    // Stop looking for this pair when the next sample would normally be due.
    const uint32_t readLatencyUs = micros() - imuTimeUs;
    if (readLatencyUs >= imuPeriod)
    {
        ++stats_.imuMissed;
        imuPending = false;
        return false;
    }

    if (newEdges != 0) stats_.maxImuReadLatencyUs = std::max(stats_.maxImuReadLatencyUs, readLatencyUs);
    UUtzinger_BMI323::Sample sample{};
    const int8_t status = imu.readSample(sample);
    if (status == UUtzinger_BMI323::kNoNewData)
    {
        // Keep the event pending so the next loop pass can try again.
        return false;
    }
    imuPending = false;
    if (status != BMI3_OK)
    {
        ++stats_.imuErrors;
        stats_.lastImuError = status;
        return false;
    }

    // Discard a read that could span a new conversion and have an ambiguous timestamp.
    if (micros() - imuTimeUs >= imuPeriod || snapshot(imuIrq).count != stats_.imuEdges)
    {
        ++stats_.imuMissed;
        return false;
    }

    // Apply calibration before changing frames. Use the interrupt timestamp
    // rather than the later I2C read time.
    const FusionVector nativeAccel{{sample.ax_g, sample.ay_g, sample.az_g}};
    const FusionVector nativeGyro{{sample.gx_dps, sample.gy_dps, sample.gz_dps}};
    const FusionVector accel = imuToBody.apply(calibration_.accelCalibration.apply(nativeAccel));
    const FusionVector gyro = imuToBody.apply(calibration_.gyroCalibration.apply(nativeGyro));
    lastImuSample_ = {imuTimeUs, gyro, accel, nativeAccel};
    ++stats_.imuSamples;
    return true;
}
