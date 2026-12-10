/*
 * Activity Brick v2 fusion bench test for Feather ESP32-S3.
 *
 * The BMI323 (D5, pulsed INT1) sets the Fusion update rate. The BMM350
 * (D6, latched INT) supplies the slower magnetic heading reference. The
 * interrupt handlers only record edge counts and host timestamps. loop()
 * owns the shared I2C bus, waits for a fresh accel/gyro pair, and selects
 * the most recent magnetic reading at or before the IMU timestamp.
 *
 * Each sample is calibrated in native sensor axes and then mapped into
 * body forward/right/down. Fusion produces Euler angles and NED linear
 * acceleration. A simple bench motion detector supplies the moving flag
 * for the optional velocity and relative position estimates.
 *
 * Open USB Serial at the configured baud (115200 by default) and keep the
 * brick still during startup.
 * CSV rows report samples. Lines prefixed with # report setup and timing.
 * Send ? for the serial commands.
 * Confirm the rates, axis signs, and stillness on the assembled board.
 */

#include <Arduino.h>
#include <cmath>
#include <UUtzinger_BMI323.h>
#include <UUtzinger_BMM350.h>
#include <UUtzinger_Fusion.h>
#include "../ActivityBrickV2Board.h"

namespace Board = ActivityBrickV2;
namespace Imu = Board::Bmi323;
namespace Mag = Board::Bmm350;

struct FusionSettings
{
    uint32_t maxMagAgePeriods = 2;
    uint32_t stillTimeUs = 250000;
    float stillGyroDps = 3.0f;
    float stillAccelG = 0.06f;
    // Apply native-axis calibration before the board mounting rotation.
    UUtzinger_InertialCalibration accelCalibration{};
    UUtzinger_InertialCalibration gyroCalibration{};
    UUtzinger_MagnetometerCalibration magCalibration{};
};

// Programmer settings. Edit the shared board profile for wiring and sampling.
constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kPrintEvery = 4; // Print one row per N IMU samples.
constexpr bool kShowMotionAtStartup = false;

// Replace the default identity calibrations with measurements in native sensor axes.
// Inertial fields are offset and sensitivity. Magnetic fields are hardIron,
// softIron, sensitivity, and the residual body-frame misalignment rotation.
const FusionSettings kFusionSettings{
    2,         // Maximum magnetic age in sample periods (80 ms at 25 Hz).
    250000,    // If gyr and acc are below threshold for 250ms device is still (us).
    3.0f,      // Still if angular rate below 3 (deg/s).
    0.06f,     // Still if gravity is below 0.06 (g).
    {}, {}, {} // Empty Accelerometer, gyroscope, magnetometer calibration.
};

static_assert(kPrintEvery > 0, "Print interval must be at least one sample.");
// Interrupt acquisition and Fusion. The foreground loop owns the I2C bus.
// Interrupt handlers only record the data-ready edge count and timestamp.
class FusionAcquisition
{
public:
    struct Stats
    {
        // Edges are rising data-ready interrupts counted by the ISR and copied into the foreground stats.
        uint32_t imuEdges = 0;
        uint32_t magEdges = 0;
        // Samples are successful reads with usable timestamps. The IMU count tracks accel/gyro
        // pairs passed to Fusion, and the mag count tracks magnetic readings saved for reference.
        uint32_t imuSamples = 0;
        uint32_t magSamples = 0;
        // Missed counts events that were superseded, timed out waiting for an IMU pair,
        // or produced a read whose timestamp could no longer be matched to the conversion.
        uint32_t imuMissed = 0;
        uint32_t magMissed = 0;
        // Errors count driver read failures. A "no new data" reply is normal while waiting.
        // Multiple failed retries of one magnetic event can each increment magErrors.
        uint32_t imuErrors = 0;
        uint32_t magErrors = 0;
        int8_t lastImuError = BMI3_OK;
        int8_t lastMagError = BMM350_OK;
        uint32_t fusionSkipped = 0;
        uint32_t fusionGaps = 0;
    };

    struct Sample
    {
        uint32_t timestampUs = 0;
        FusionVector gyroDps{};
        FusionVector accelG{};
        bool moving = false;
    };

    struct TurnMeasurement
    {
        bool active = false;
        uint32_t previousUs = 0;
        float previousGyroZDps = 0;
        float startYawDeg = 0;
        float gyroTurnDeg = 0;
        uint32_t gaps = 0;
    };

    // Configure and verify both sensors before turning on their interrupt outputs.
    bool begin(TwoWire& wire, const FusionSettings& settings)
    {
        if (ready) return true;
        setupOperation = nullptr;
        setupStatus = 0;
        settings_ = settings;
        maxMagAgeUs = settings_.maxMagAgePeriods * kMagPeriodUs;
        using Axis = UUtzinger_AxisMap::Axis;
        UUtzinger_Fusion::Settings fusionSettings;
        fusionSettings.sampleRateHz = Board::Bmi323::kSampleRateHz;
        fusionSettings.gyroRangeDps = Board::Bmi323::kGyroRangeDps;
        fusionSettings.maxMagAgeUs = maxMagAgeUs;
        if (!imuToBody.set(static_cast<Axis>(Board::Bmi323::kForwardAxis), static_cast<Axis>(Board::Bmi323::kRightAxis)) ||
            !magToBody.set(static_cast<Axis>(Board::Bmm350::kForwardAxis), static_cast<Axis>(Board::Bmm350::kRightAxis)) ||
            !fusion.begin(fusionSettings))
        {
            return setupFailure("Fusion settings or axis map");
        }
        if (!initializeSensors(wire)) return false;

        imuIrq.count = 0;
        imuIrq.timeUs = 0;
        magIrq.count = 0;
        magIrq.timeUs = 0;
        pinMode(Board::Bmi323::kDataReady, INPUT);
        pinMode(Board::Bmm350::kDataReady, INPUT);
        attachInterruptArg(digitalPinToInterrupt(Board::Bmi323::kDataReady), onImuReady, this, RISING);
        attachInterruptArg(digitalPinToInterrupt(Board::Bmm350::kDataReady), onMagReady, this, RISING);
        ready = checkSetup("BMM350 enable INT", magnetometer.setDataReadyOutput(true)) &&
                checkSetup("BMI323 enable INT1", imu.setDataReadyOutput(true));
        if (!ready)
        {
            detachInterrupt(digitalPinToInterrupt(Board::Bmi323::kDataReady));
            detachInterrupt(digitalPinToInterrupt(Board::Bmm350::kDataReady));
            imu.setDataReadyOutput(false);
            magnetometer.setDataReadyOutput(false);
        }
        return ready;
    }

    // Service the latched magnetic interrupt first, then update Fusion for any ready IMU pair.
    // Returns true when Fusion produces a regular update for lastSample().
    bool service()
    {
        if (!ready) return false;
        serviceMagnetometer();
        return serviceImu();
    }

    bool isReady() const { return ready; }
    const char* failedOperation() const { return setupOperation; }
    int8_t failedStatus() const { return setupStatus; }
    uint8_t imuChipId() const { return imu.chipId(); }
    uint8_t magChipId() const { return magnetometer.chipId(); }
    const Stats& stats() const { return stats_; }
    const Sample& lastSample() const { return lastSample_; }
    bool lastSampleReady() const { return lastSampleReady_; }
    const UUtzinger_Fusion& filter() const { return fusion; }
    void resetPosition() { fusion.motion().resetPosition(); }
    const TurnMeasurement& turn() const { return turn_; }
    void startTurn()
    {
        turn_ = {true, lastSample_.timestampUs, lastSample_.gyroDps.axis.z, fusion.eulerDegrees().angle.yaw};
    }
    void stopTurn() { turn_.active = false; }

    bool latestMagneticField(FusionVector& native, FusionVector& body) const
    {
        if (!latestMag.valid) return false;
        native = latestNativeField_;
        body = latestMag.sample.field;
        return true;
    }

private:
    static constexpr uint32_t kPairTimeoutUs = 1000000UL / Board::Bmi323::kSampleRateHz;
    static constexpr uint32_t kMagPeriodUs = 1000000UL / Board::Bmm350::kSampleRateHz;
    static constexpr uint32_t kMagRetryIntervalUs = 2000;

    struct ReadyEvent
    {
        uint32_t count;
        uint32_t timeUs;
    };

    struct MagneticReading
    {
        UUtzinger_Fusion::MagneticSample sample{};
        bool valid = false;
    };

    // Each ISR records only an edge count and host timestamp.
    static void ARDUINO_ISR_ATTR onImuReady(void* context)
    {
        auto& acquisition = *static_cast<FusionAcquisition*>(context);
        acquisition.recordEdge(acquisition.imuIrq);
    }

    static void ARDUINO_ISR_ATTR onMagReady(void* context)
    {
        auto& acquisition = *static_cast<FusionAcquisition*>(context);
        acquisition.recordEdge(acquisition.magIrq);
    }

    void ARDUINO_ISR_ATTR recordEdge(volatile ReadyEvent& event)
    {
        const uint32_t nowUs = micros();
        portENTER_CRITICAL_ISR(&interruptLock);
        event.timeUs = nowUs;
        event.count = event.count + 1;
        portEXIT_CRITICAL_ISR(&interruptLock);
    }

    // Retain the failed operation for diagnostics after the serial monitor attaches.
    bool setupFailure(const char* operation, int8_t status = 0)
    {
        setupOperation = operation;
        setupStatus = status;
        return false;
    }

    bool checkSetup(const char* operation, int8_t status)
    {
        return status == 0 || setupFailure(operation, status);
    }

    // Copies the ISR's count and timestamp together under the interrupt lock.
    ReadyEvent snapshot(const volatile ReadyEvent& event)
    {
        portENTER_CRITICAL(&interruptLock);
        const ReadyEvent copy{event.count, event.timeUs};
        portEXIT_CRITICAL(&interruptLock);
        return copy;
    }

    // Applies the board profile's BMI323 output rate, modes, ranges, and averaging.
    int8_t setImuSampling()
    {
        auto sampling = UUtzinger_BMI323::defaultSampling();
        sampling.accel.odr = sampling.gyro.odr = Board::Bmi323::kOdrSetting;
        sampling.accel.range = Board::Bmi323::kAccelRangeSetting;
        sampling.gyro.range = Board::Bmi323::kGyroRangeSetting;
        sampling.accel.acc_mode = sampling.gyro.gyr_mode = Board::Bmi323::kModeSetting;
        sampling.accel.avg_num = sampling.gyro.avg_num = Board::Bmi323::kAveragingSetting;
        return imu.setSampling(sampling);
    }

    // Reads the BMI323 sampling configuration back and checks it against the board profile.
    bool checkImuConfig()
    {
        UUtzinger_BMI323::Sampling sampling{};
        if (!checkSetup("BMI323 read sampling", imu.getSampling(sampling)))
        {
            return false;
        }
        if (sampling.accel.odr != Board::Bmi323::kOdrSetting || sampling.gyro.odr != Board::Bmi323::kOdrSetting ||
            sampling.accel.range != Board::Bmi323::kAccelRangeSetting || sampling.gyro.range != Board::Bmi323::kGyroRangeSetting ||
            sampling.accel.acc_mode != Board::Bmi323::kModeSetting || sampling.gyro.gyr_mode != Board::Bmi323::kModeSetting ||
            sampling.accel.avg_num != Board::Bmi323::kAveragingSetting || sampling.gyro.avg_num != Board::Bmi323::kAveragingSetting)
        {
            return setupFailure("BMI323 sampling readback differs from board profile");
        }
        return true;
    }

    // Starts both I2C sensors and verifies their sampling settings.
    bool initializeSensors(TwoWire& wire)
    {
        // Verify the programmed settings before enabling either data-ready output.
        if (!checkSetup("BMI323 begin", imu.begin(wire, Board::Bmi323::kAddress)) ||
            !checkSetup("BMI323 set sampling", setImuSampling()) || !checkImuConfig())
        {
            return false;
        }

        const auto expectedRate = static_cast<bmm350_data_rates>(Board::Bmm350::kOdrSetting);
        const auto expectedAveraging = static_cast<bmm350_performance_parameters>(Board::Bmm350::kAveragingSetting);
        bmm350_data_rates rate{};
        bmm350_performance_parameters averaging{};
        if (!checkSetup("BMM350 begin", magnetometer.begin(wire, Board::Bmm350::kAddress)) ||
            !checkSetup("BMM350 set sampling", magnetometer.setSampling(expectedRate, expectedAveraging)) ||
            !checkSetup("BMM350 read sampling", magnetometer.getSampling(rate, averaging)))
        {
            return false;
        }
        if (rate != expectedRate || averaging != expectedAveraging)
        {
            return setupFailure("BMM350 sampling readback differs from board profile");
        }

        return true;
    }

    // Checks the BMM350 interrupt record on every pass through loop().
    // Reads I2C after a new edge or when retrying a pending latched interrupt.
    // Keeps the two newest calibrated fields so an older IMU pair can use the right timestamp.
    void serviceMagnetometer()
    {
        // Copy the ISR's count and timestamp together. A counter change means
        // at least one edge arrived since the last one we took for processing.
        const ReadyEvent event = snapshot(magIrq);
        const uint32_t newEdges = event.count - stats_.magEdges;
        const uint32_t nowUs = micros();
        // Expire cached readings even when the sensor stops interrupting.
        if (latestMag.valid && nowUs - latestMag.sample.timestampUs > maxMagAgeUs + kPairTimeoutUs)
        {
            latestMag.valid = false;
        }
        if (previousMag.valid && nowUs - previousMag.sample.timestampUs > maxMagAgeUs + kPairTimeoutUs)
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
        if (micros() - magTimeUs >= kMagPeriodUs || snapshot(magIrq).count != stats_.magEdges)
        {
            ++stats_.magMissed;
            return;
        }

        // Apply native correction, nominal mount, and residual magnetic alignment.
        latestNativeField_ = {{sample.x_uT, sample.y_uT, sample.z_uT}};
        previousMag = latestMag;
        latestMag.sample = {settings_.magCalibration.apply(latestNativeField_, magToBody), magTimeUs};
        latestMag.valid = true;
        ++stats_.magSamples;
    }

    // Returns the newest fresh magnetic reading at or before the IMU timestamp.
    const UUtzinger_Fusion::MagneticSample* magneticAt(uint32_t timeUs)
    {
        // An IMU pair can finish after a newer mag sample is serviced. Keep the
        // previous mag sample so this pair can still use past magnetic feedback.
        // Unsigned subtraction handles micros() rollover and rejects future samples.
        if (latestMag.valid && timeUs - latestMag.sample.timestampUs <= maxMagAgeUs)
        {
            return &latestMag.sample;
        }
        if (previousMag.valid && timeUs - previousMag.sample.timestampUs <= maxMagAgeUs)
        {
            return &previousMag.sample;
        }
        return nullptr;
    }

    // Applies the motion thresholds and requires a quiet interval before declaring stillness.
    bool detectMotion(uint32_t timeUs, FusionVector gyroDps, FusionVector accelG)
    {
        if (fusion.flags().startup)
        {
            moving = false;
            return false;
        }

        // Use the previous orientation to estimate gravity in the body frame.
        const FusionMatrix bodyToNed = FusionQuaternionToMatrix(fusion.quaternion());
        const FusionVector downInBody{{bodyToNed.element.zx, bodyToNed.element.zy, bodyToNed.element.zz}};
        const FusionVector linearG = FusionVectorAdd(accelG, downInBody);
        if (FusionVectorNormSquared(gyroDps) > settings_.stillGyroDps * settings_.stillGyroDps ||
            FusionVectorNormSquared(linearG) > settings_.stillAccelG * settings_.stillAccelG)
        {
            lastMovingUs = timeUs;
            moving = true;
        }
        else if (moving && timeUs - lastMovingUs >= settings_.stillTimeUs)
        {
            moving = false;
        }
        return moving;
    }

    // Checks the BMI323 interrupt record on every pass through loop().
    // A gyro edge starts a pending read. If accel data is still on its way,
    // later passes retry until both channels are ready or one sample period expires.
    // Updates Fusion at the gyro edge timestamp with the paired sample and a fresh magnetic reference.
    bool serviceImu()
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
        if (micros() - imuTimeUs >= kPairTimeoutUs)
        {
            ++stats_.imuMissed;
            imuPending = false;
            return false;
        }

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
        if (micros() - imuTimeUs >= kPairTimeoutUs || snapshot(imuIrq).count != stats_.imuEdges)
        {
            ++stats_.imuMissed;
            return false;
        }

        // Apply calibration before changing frames. Feed Fusion the interrupt
        // timestamp rather than the later I2C read time.
        const FusionVector nativeAccel{{sample.ax_g, sample.ay_g, sample.az_g}};
        const FusionVector nativeGyro{{sample.gx_dps, sample.gy_dps, sample.gz_dps}};
        const FusionVector accel = imuToBody.apply(settings_.accelCalibration.apply(nativeAccel));
        const FusionVector gyro = imuToBody.apply(settings_.gyroCalibration.apply(nativeGyro));
        if (turn_.active)
        {
            const uint32_t elapsedUs = imuTimeUs - turn_.previousUs;
            if (elapsedUs > kPairTimeoutUs * 3 / 2) ++turn_.gaps;
            else turn_.gyroTurnDeg += (turn_.previousGyroZDps + gyro.axis.z) * (0.5e-6f * elapsedUs);
            turn_.previousUs = imuTimeUs;
            turn_.previousGyroZDps = gyro.axis.z;
        }
        const bool sampleMoving = detectMotion(imuTimeUs, gyro, accel);
        lastSample_ = {imuTimeUs, gyro, accel, sampleMoving};
        // Choose a mag sample no newer than this IMU pair, or continue without mag feedback.
        const auto result = fusion.update(imuTimeUs, gyro, accel, sampleMoving, magneticAt(imuTimeUs));
        ++stats_.imuSamples;
        if (result == UUtzinger_Fusion::UpdateResult::ResumedAfterGap)
        {
            ++stats_.fusionGaps;
        }
        else if (result != UUtzinger_Fusion::UpdateResult::Updated)
        {
            ++stats_.fusionSkipped;
        }
        lastSampleReady_ = result == UUtzinger_Fusion::UpdateResult::Updated;
        return lastSampleReady_;
    }

    FusionSettings settings_{};
    Stats stats_{};
    Sample lastSample_{};
    bool lastSampleReady_ = false;
    TurnMeasurement turn_{};
    UUtzinger_BMI323 imu;
    UUtzinger_BMM350 magnetometer;
    UUtzinger_Fusion fusion;
    UUtzinger_AxisMap imuToBody;
    UUtzinger_AxisMap magToBody;
    uint32_t maxMagAgeUs = 0;
    bool ready = false;
    const char* setupOperation = nullptr;
    int8_t setupStatus = 0;

    portMUX_TYPE interruptLock = portMUX_INITIALIZER_UNLOCKED;
    volatile ReadyEvent imuIrq{};
    volatile ReadyEvent magIrq{};
    uint32_t imuTimeUs = 0;
    uint32_t magTimeUs = 0;
    bool imuPending = false;
    bool magPending = false;
    uint32_t magLastAttemptUs = 0;
    MagneticReading latestMag;
    MagneticReading previousMag;
    FusionVector latestNativeField_{};
    uint32_t lastMovingUs = 0;
    bool moving = false;
};

FusionAcquisition acquisition;
bool showMotionEstimates = kShowMotionAtStartup;
bool streaming = true;
float imuRateHz = 0;
float magRateHz = 0;

// Prints the CSV column names for the current output mode.
void printHeader()
{
    Serial.printf("%10s,%9s,%9s,%9s,%6s,%7s,%9s,%8s,%10s,%10s,%10s",
                  "time_us", "roll_deg", "pitch_deg", "yaw_deg", "moving", "startup",
                  "mag_fresh", "mag_used", "an_mps2", "ae_mps2", "ad_mps2");
    if (showMotionEstimates)
    {
        Serial.printf(",%12s,%12s,%12s,%12s,%12s,%12s",
                      "vn_mps", "ve_mps", "vd_mps", "pn_m", "pe_m", "pd_m");
    }
    Serial.println();
}

// Prints one CSV row with orientation, magnetic status, and motion estimates.
void printSample(uint32_t timeUs, bool moving)
{
    const auto& fusion = acquisition.filter();
    const auto angles = fusion.eulerDegrees().angle;
    const auto& state = fusion.motion().state();
    const auto acceleration = state.earthAccelerationMps2.axis;
    const bool freshMag = fusion.hasFreshMagnetometer();
    const bool magUsed = freshMag && !fusion.diagnostics().magnetometerIgnored;
    Serial.printf("%10lu,%9.2f,%9.2f,%9.2f,%6u,%7u,%9u,%8u,%10.4f,%10.4f,%10.4f",
                  static_cast<unsigned long>(timeUs), angles.roll, angles.pitch, angles.yaw,
                  static_cast<unsigned>(moving), static_cast<unsigned>(fusion.flags().startup),
                  static_cast<unsigned>(freshMag), static_cast<unsigned>(magUsed),
                  acceleration.x, acceleration.y, acceleration.z);
    if (showMotionEstimates)
    {
        const auto velocity = state.velocityMps.axis;
        const auto position = state.positionM.axis;
        Serial.printf(",%12.4f,%12.4f,%12.4f,%12.4f,%12.4f,%12.4f",
                      velocity.x, velocity.y, velocity.z, position.x, position.y, position.z);
    }
    Serial.println();
}

void printHelp()
{
    Serial.println("# Activity Brick v2 Fusion test");
    Serial.println("#   ?  Show this help");
    Serial.println("#   z  Pause or resume serial streaming. Acquisition and Fusion continue.");
    Serial.println("#   s  Show sensor rates, counters, and the latest Fusion sample");
    Serial.println("#   v  Toggle velocity and relative position columns");
    Serial.println("#   Z  Zero relative position");
    Serial.println("#   d  Start or finish a level turn comparison");
    Serial.println("# Keep the brick still until startup=0.");
}

void printTurnField()
{
    FusionVector native{}, body{};
    if (acquisition.latestMagneticField(native, body))
    {
        Serial.printf("# Field uT native=(%+.2f,%+.2f,%+.2f) body=(%+.2f,%+.2f,%+.2f) magnitude=%.2f\n",
                      native.axis.x, native.axis.y, native.axis.z, body.axis.x, body.axis.y, body.axis.z,
                      std::sqrt(FusionVectorNormSquared(native)));
    }
    else Serial.println("# No recent magnetic field sample.");
}

void printStatus()
{
    const auto& stats = acquisition.stats();
    Serial.printf("# imu_hz=%.1f mag_hz=%.1f imu_edges=%lu mag_edges=%lu imu_missed=%lu mag_missed=%lu "
                  "imu_errors=%lu mag_errors=%lu imu_last=%d mag_last=%d fusion_skipped=%lu fusion_gaps=%lu\n",
                  imuRateHz, magRateHz,
                  static_cast<unsigned long>(stats.imuEdges), static_cast<unsigned long>(stats.magEdges),
                  static_cast<unsigned long>(stats.imuMissed), static_cast<unsigned long>(stats.magMissed),
                  static_cast<unsigned long>(stats.imuErrors), static_cast<unsigned long>(stats.magErrors),
                  stats.lastImuError, stats.lastMagError, static_cast<unsigned long>(stats.fusionSkipped),
                  static_cast<unsigned long>(stats.fusionGaps));
}

// Update rates every second even while automatic reports are muted.
void reportRates()
{
    static uint32_t previousMs = millis();
    static uint32_t previousImuSamples = 0;
    static uint32_t previousMagSamples = 0;
    const uint32_t nowMs = millis();
    const uint32_t elapsedMs = nowMs - previousMs;
    if (elapsedMs < 1000) return;

    const auto& stats = acquisition.stats();
    imuRateHz = (stats.imuSamples - previousImuSamples) * 1000.0f / elapsedMs;
    magRateHz = (stats.magSamples - previousMagSamples) * 1000.0f / elapsedMs;
    previousMs = nowMs;
    previousImuSamples = stats.imuSamples;
    previousMagSamples = stats.magSamples;
    if (streaming && Serial) printStatus();
}

void handleCommand(int command)
{
    switch (command)
    {
        case '?':
            printHelp();
            break;
        case 'z':
            streaming = !streaming;
            Serial.printf("# Fusion streaming %s.\n", streaming ? "on" : "off");
            if (streaming && acquisition.isReady()) printHeader();
            break;
        case 's':
            if (!acquisition.isReady())
            {
                Serial.println("# Fusion acquisition unavailable.");
                break;
            }
            printStatus();
            if (acquisition.lastSampleReady())
            {
                const auto& sample = acquisition.lastSample();
                if (!streaming) printHeader();
                printSample(sample.timestampUs, sample.moving);
            }
            break;
        case 'v':
            showMotionEstimates = !showMotionEstimates;
            Serial.printf("# Velocity and position columns %s.\n", showMotionEstimates ? "on" : "off");
            if (streaming && acquisition.isReady()) printHeader();
            break;
        case 'Z':
            if (acquisition.isReady())
            {
                acquisition.resetPosition();
                Serial.println("# Relative position zeroed.");
            }
            break;
        case 'd':
            if (acquisition.turn().active)
            {
                acquisition.stopTurn();
                const auto& turn = acquisition.turn();
                const float yaw = acquisition.filter().eulerDegrees().angle.yaw;
                Serial.printf("# Turn start=%.2f end=%.2f fused=%+.2f deg gyro_z=%+.2f deg gyro_gaps=%lu\n",
                              turn.startYawDeg, yaw, std::remainder(yaw - turn.startYawDeg, 360.0f),
                              turn.gyroTurnDeg, static_cast<unsigned long>(turn.gaps));
            }
            else
            {
                if (!acquisition.lastSampleReady() || acquisition.filter().flags().startup)
                {
                    Serial.println("# Wait for a Fusion sample with startup=0.");
                    break;
                }
                acquisition.startTurn();
                Serial.printf("# Turn start yaw=%.2f deg. Keep the brick level, then send d again.\n",
                              acquisition.turn().startYawDeg);
            }
            printTurnField();
            break;
    }
}

// Starts USB and sensor acquisition, then prints the active bench profile.
void setup()
{
    Serial.begin(kSerialBaud);
    const uint32_t startedMs = millis();
    while (!Serial && millis() - startedMs < 2000)
    {
        delay(1);
    }
    printHelp();
    if (!Wire.begin(Board::I2c::kSda, Board::I2c::kScl, Board::I2c::kClockHz))
    {
        Serial.println("# I2C initialization failed.");
        return;
    }
    if (!acquisition.begin(Wire, kFusionSettings))
    {
        Serial.printf("# %s failed (%d)\n", acquisition.failedOperation(), acquisition.failedStatus());
        return;
    }

    Serial.printf("# BMI323 id=0x%02X %u Hz low-power AVG%u +/-%u g +/-%u dps INT1=D%u\n",
                  acquisition.imuChipId(), Imu::kSampleRateHz, 1U << Imu::kAveragingSetting,
                  Imu::kAccelRangeG, Imu::kGyroRangeDps, Imu::kDataReady);
    Serial.printf("# BMM350 id=0x%02X %u Hz normal AVG%u INT=D%u\n", acquisition.magChipId(),
                  Mag::kSampleRateHz, 1U << Mag::kAveragingSetting, Mag::kDataReady);
    printHeader();
}

// Services sensor events, decimates bench CSV rows, and handles local test commands.
void loop()
{
    handleCommand(Serial.read());
    if (!acquisition.isReady())
    {
        delay(10);
        return;
    }

    if (acquisition.service() && streaming && acquisition.stats().imuSamples % kPrintEvery == 0 && Serial)
    {
        const auto& sample = acquisition.lastSample();
        printSample(sample.timestampUs, sample.moving);
    }
    reportRates();
    delay(1);
}
