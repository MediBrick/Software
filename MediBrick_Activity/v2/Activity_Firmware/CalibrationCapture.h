#pragma once

#include <FS.h>
#include <memory>
#include "SensorAcquisition.h"

class CalibrationCapture {
public:
    static constexpr uint32_t kDurationUs = 120000000;
    static constexpr uint32_t kRowPeriodUs = 40000;
    static constexpr uint8_t kStepCount = 12;

    struct Pose {
        const char* turn;
        const char* oledLine1;
        const char* oledLine2;
        const char* target;
    };

    struct Guide {
        const Pose* pose = nullptr;
        uint8_t step = 0;
        bool holding = false;

        uint8_t phase() const { return 2 * step + holding; }
    };

    struct AccelPose {
        FusionVector meanG{};
        uint32_t timestampUs = 0;  // Midpoint of the accepted sample interval.
        float rmsG = 0.0f;
        uint16_t samples = 0;
        uint8_t step = 0;
    };

    struct AccelSelection {
        AccelPose poses[kStepCount];
        uint8_t count = 0;
        uint8_t usableHolds = 0;
        uint8_t faceMask = 0;  // Bits 0–5 represent +X, -X, +Y, -Y, +Z, -Z.
    };

    enum class AccelFitStatus { TooFewPoses, IllConditioned, InvalidModel, Ready };

    struct AccelFitResult {
        AccelFitStatus status = AccelFitStatus::TooFewPoses;
        FusionVector offsetG{};
        FusionVector sensitivity{};
        double condition = 0.0;
        float rmsG = 0.0f;
        float peakG = 0.0f;
    };

    struct CalibrationReference {
        enum class Source { Settings, Gnss, Site };
        float mps2 = UUtzinger_Motion::kStandardGravity;
        Source source = Source::Settings;
        float magneticUt = 0.0f;
    };

    struct MagModel {
        FusionVector hardIronUt{};
        FusionMatrix softIron{};  // Symmetric positive-definite correction from the ellipsoid.
        float fieldUt = 0.0f;
        double condition = 0.0;
    };

    struct MagFitSample {
        FusionVector fieldUt;
        uint32_t timeUs;
        float weight;  // The QR row and right-hand side are scaled by sqrt(weight).
    };

    class MagFitInput {
    public:
        size_t count() const { return capture_.count_; }
        MagFitSample sample(size_t index) const;

    private:
        friend class CalibrationCapture;
        explicit MagFitInput(const CalibrationCapture& capture) : capture_(capture) {}

        const CalibrationCapture& capture_;
        const MagModel* provisional_ = nullptr;
        float residualCenterUt_ = 0.0f;
        float residualLimitUt_ = 0.0f;
    };

    enum class MagSolveStatus { Solved, IllConditioned, InvalidModel, Failed };
    // A solver must check rank, conditioning, and ellipsoid validity before returning Solved.
    using MagSolver = MagSolveStatus (*)(const MagFitInput&, MagModel&);

    enum class MagFitStatus {
        NoSamples, TooFewSamples, AwaitingSolver, IllConditioned, SolverFailed,
        InvalidModel, Disturbed, OutOfMemory, Ready
    };

    struct MagFitResult {
        MagFitStatus status = MagFitStatus::NoSamples;
        size_t samples = 0;
        size_t downweighted = 0;
        uint8_t octantMask = 0;
        double condition = 0.0;
        float rmsUt = 0.0f;
        float peakUt = 0.0f;
        float volumePreservingFieldUt = 0.0f;
        MagModel model{};  // Available only when status is Ready.
    };

    const char* start(uint32_t nowUs);
    const char* start(uint32_t nowUs, CalibrationReference gravity);
    void record(const SensorAcquisition& acquisition);
    static MagSolveStatus solveMagnetometerQr(const MagFitInput& input, MagModel& model);
    bool finishIfDue(uint32_t nowUs, MagSolver solveMag = solveMagnetometerQr);
    void discard();
    bool recording() const { return recording_; }
    Guide guide(uint32_t nowUs) const;
    uint32_t remainingSeconds(uint32_t nowUs) const;
    size_t count() const { return count_; }
    const AccelSelection& accelSelection() const { return accelSelection_; }
    const AccelFitResult& accelFitResult() const { return accelFitResult_; }
    CalibrationReference calibrationReference() const { return calibrationReference_; }
    const MagFitResult& magFitResult() const { return magFitResult_; }
    bool pendingSave() const { return rows_ && !recording_ && count_; }

    // A null error means the complete CSV was saved and its RAM was released.
    const char* save();
    const char* startExport();
    bool exporting() const { return exporting_; }
    size_t readExport(char* dest, size_t capacity);
    bool exportComplete() const;
    void endExport();

private:
    struct Row {
        uint32_t accelUs;
        uint32_t magUs;
        FusionVector accel;
        FusionVector mag;
    };
    static constexpr size_t kCapacity = kDurationUs / kRowPeriodUs;
    static constexpr uint32_t kStepUs = kDurationUs / kStepCount;
    static constexpr uint32_t kHoldOffsetUs = kStepUs / 2;
    static constexpr double kMaxFitCondition = 10000.0;
    static_assert(sizeof(Row) == 32, "Capture RAM budget assumes 32 bytes per pair.");
    static int formatRow(char* dest, size_t capacity, const Row& row);
    AccelPose evaluateAccelWindow(size_t begin, size_t end, uint8_t step) const;
    void selectAccelPoses();
    AccelFitResult fitAccelerometer() const;
    MagFitResult fitMagnetometer(MagSolver solve) const;
    enum class StorageState { Mounted, Blank, Missing, Unavailable };
    StorageState mount(bool allowBlankInitialization);

    std::unique_ptr<Row[]> rows_;
    AccelSelection accelSelection_;
    AccelFitResult accelFitResult_;
    CalibrationReference calibrationReference_;
    MagFitResult magFitResult_;
    fs::FS* fs_ = nullptr;
    File exportFile_;
    uint32_t startedUs_ = 0;
    uint32_t lastSlot_ = 0;
    size_t count_ = 0;
    size_t exportIndex_ = 0;
    bool recording_ = false;
    bool exporting_ = false;
    bool exportHeader_ = false;
};
