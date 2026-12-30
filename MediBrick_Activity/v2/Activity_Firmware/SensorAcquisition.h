#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BMP581_Arduino_Library.h>
#include <UUtzinger_BMI323.h>
#include <UUtzinger_BMM350.h>
#include <UUtzinger_Fusion.h>
#include <freertos/semphr.h>

struct SensorCalibration
{
    // Correct native sensor readings, then align the magnetic field in body axes.
    UUtzinger_InertialCalibration accelCalibration{};
    UUtzinger_InertialCalibration gyroCalibration{};
    UUtzinger_MagnetometerCalibration magCalibration{};
};

struct SensorSampling
{
    UUtzinger_BMI323::Sampling imu;
    bmm350_data_rates magRate;
    bmm350_performance_parameters magAverage;
    uint32_t imuPeriodUs;
    uint32_t magPeriodUs;
    uint32_t maxMagAgeUs;
};

struct BarometerSampling
{
    uint8_t rateHz;
    uint8_t odr;
    uint8_t pressureOsr;
    uint8_t temperatureOsr;
    uint8_t pressureIir;

    constexpr uint32_t periodUs() const { return 1000000UL / rateHz; }
};

// Interrupt handlers record data-ready edges and can wake the foreground task.
class SensorAcquisition
{
public:
    struct Stats
    {
        // Edges are rising data-ready interrupts counted by the ISR and copied into the foreground stats.
        uint32_t imuEdges = 0;
        uint32_t magEdges = 0;
        uint32_t baroEdges = 0;
        // Samples are successful reads with usable timestamps. The IMU count tracks completed
        // accel/gyro pairs. Mag and baro counts track accepted field and pressure readings.
        uint32_t imuSamples = 0;
        uint32_t magSamples = 0;
        uint32_t baroSamples = 0;
        // Missed counts events that were superseded, timed out waiting for an IMU pair,
        // or produced a read whose timestamp could no longer be matched to the conversion.
        uint32_t imuMissed = 0;
        uint32_t magMissed = 0;
        uint32_t baroMissed = 0;
        // Errors count driver read failures. A "no new data" reply is normal while waiting.
        // Multiple failed retries of one magnetic event can each increment magErrors.
        uint32_t imuErrors = 0;
        uint32_t magErrors = 0;
        uint32_t baroErrors = 0;
        uint32_t maxImuReadLatencyUs = 0;
        uint32_t maxMagReadLatencyUs = 0;
        uint32_t maxBaroReadLatencyUs = 0;
        int8_t lastImuError = BMI3_OK;
        int8_t lastMagError = BMM350_OK;
        int8_t lastBaroError = BMP5_OK;
        const char* lastBaroErrorOperation = nullptr;
    };

    struct ImuSample
    {
        uint32_t timestampUs = 0;
        FusionVector gyroDps{};
        FusionVector accelG{};
        FusionVector nativeAccelG{};
    };

    struct BarometerSample
    {
        uint32_t timestampUs = 0;
        float pressurePa = 0;
        float temperatureC = 0;
    };
    struct SetupError {
        const char* operation = nullptr;
        int8_t status = 0;
    };

    // Bring up BMP581 independently of the BMI323/BMM350 profile.
    void beginBarometer(TwoWire& wire, const BarometerSampling& sampling);
    void stopBarometer();

    struct SleepStatus
    {
        int8_t imu = BMI3_OK;
        int8_t magnetometer = BMM350_OK;
        int8_t barometer = BMP5_OK;
    };
    SleepStatus prepareForDeepSleep(TwoWire& wire);

    // Stage the shared clock before startup or switch it between foreground reads.
    bool setBusClock(TwoWire& wire, uint32_t clockHz);
    bool isBusClockConfirmed() const;
    bool startBus(TwoWire& wire);
    bool stopBus(TwoWire& wire);
    struct ReleasedBusLevels
    {
        bool sampled = false;
        bool sda = false;
        bool scl = false;
    };
    bool restartBus(TwoWire& wire, ReleasedBusLevels* released = nullptr);

    void initializeDataReadyWake();
    void setDataReadyWakeEnabled(bool enabled);
    bool waitForDataReady(TickType_t timeout);
    bool hasPendingRead() const;
    void resetReadLatency();

    // Start the shared I2C bus and verify the sensor settings before enabling interrupts.
    bool begin(TwoWire& wire, const SensorCalibration& calibration, const SensorSampling& config);

    // Detach host callbacks and discard pending reads before changing the profile.
    void stop();

    // Service the latched magnetic interrupt first, then look for a fresh IMU pair.
    // Returns true when lastImuSample() holds a newly acquired pair.
    bool service();

    // Read only on a new D9 edge. Older or ambiguous register snapshots count as missed.
    void serviceBarometer();

    const BarometerSample* recentBarometer() const;

    int8_t barometerSetupStatus() const;
    bool isBarometerReady() const;
    const char* failedBarometerOperation() const;
    bool isReady() const;
    bool isImuReady() const { return imuReady; }
    bool isMagnetometerReady() const { return magReady; }
    const SetupError& lastImuSetupError() const { return imuSetupError; }
    const SetupError& lastMagnetometerSetupError() const { return magSetupError; }
    const char* failedOperation() const;
    int8_t failedStatus() const;
    const Stats& stats() const;
    const ImuSample& lastImuSample() const;

    // Returns the newest fresh magnetic reading at or before the IMU timestamp.
    const UUtzinger_Fusion::MagneticSample* magneticAt(uint32_t timeUs, FusionVector* nativeField = nullptr) const;

private:
    static constexpr uint32_t kMagRetryIntervalUs = 2000;

    struct ReadyEvent
    {
        uint32_t count;
        uint32_t timeUs;
    };

    struct MagneticReading
    {
        UUtzinger_Fusion::MagneticSample sample{};
        FusionVector nativeField{};
        bool valid = false;
    };

    static void onImuReady(void* context);
    static void onMagReady(void* context);
    static void onBarometerReady(void* context);
    void recordEdge(volatile ReadyEvent& event);
    ReadyEvent snapshot(const volatile ReadyEvent& event);
    bool setupFailure(const char* operation, int8_t status = 0);
    bool checkSetup(const char* operation, int8_t status);
    bool initializeImu(TwoWire& wire, const UUtzinger_BMI323::Sampling& requested);
    bool initializeMagnetometer(TwoWire& wire, const SensorSampling& config);
    void serviceMagnetometer();
    bool serviceImu();

    uint32_t imuPeriod = 0;
    uint32_t magPeriod = 0;
    uint32_t maxMagAge = 0;
    SensorCalibration calibration_{};
    Stats stats_{};
    ImuSample lastImuSample_{};
    UUtzinger_BMI323 imu;
    UUtzinger_BMM350 magnetometer;
    BMP581 barometer;
    UUtzinger_AxisMap imuToBody;
    UUtzinger_AxisMap magToBody;
    bool busReady = false;
    uint32_t busClockHz = 0;
    bool busClockConfirmed = true;
    bool imuInitialized = false;
    bool magInitialized = false;
    bool barometerInitialized = false;
    bool imuReady = false;
    bool magReady = false;
    const char* setupOperation = nullptr;
    int8_t setupStatus = 0;
    SetupError imuSetupError;
    SetupError magSetupError;
    int8_t baroSetupStatus = BMP5_E_COM_FAIL;
    const char* baroSetupOperation = nullptr;
    BarometerSample latestBarometer{};
    uint32_t barometerPeriodUs = 0;
    bool barometerReady = false;
    bool barometerValid = false;

    portMUX_TYPE interruptLock = portMUX_INITIALIZER_UNLOCKED;
    StaticSemaphore_t dataReadySemaphoreStorage{};
    SemaphoreHandle_t dataReadySemaphore = nullptr;
    bool dataReadyWakeEnabled = false; // Written by the foreground under interruptLock.
    volatile ReadyEvent imuIrq{};
    volatile ReadyEvent magIrq{};
    volatile ReadyEvent baroIrq{};
    uint32_t imuTimeUs = 0;
    uint32_t magTimeUs = 0;
    bool imuPending = false;
    bool magPending = false;
    uint32_t magLastAttemptUs = 0;
    MagneticReading latestMag;
    MagneticReading previousMag;
};
