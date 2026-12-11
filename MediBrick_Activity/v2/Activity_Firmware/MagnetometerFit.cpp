#include "CalibrationCapture.h"
#include "IncrementalQr.h"

#include <algorithm>
#include <cmath>
#include <new>

namespace {
constexpr size_t kMinSamples = 10;
constexpr float kMadToSigma = 1.4826f;
constexpr float kResidualLimitSigma = 3.0f;
constexpr float kResidualFloorFraction = 0.02f;
constexpr uint32_t kDisturbanceUs = 1000000;
constexpr uint32_t kMaxConsecutiveGapUs = 200000;

FusionVector correctedField(const CalibrationCapture::MagModel& model, FusionVector field) {
    return FusionMatrixMultiply(model.softIron, FusionVectorSubtract(field, model.hardIronUt));
}

float radialResidual(const CalibrationCapture::MagModel& model, FusionVector field) {
    return FusionVectorNorm(correctedField(model, field)) - model.fieldUt;
}

float median(float* values, size_t count) {
    float* middle = values + count / 2;
    std::nth_element(values, middle, values + count);
    if (count % 2) return *middle;
    return 0.5f * (*middle + *std::max_element(values, middle));
}

// Diagonalize the symmetric quadratic form while accumulating its eigenvectors.
bool diagonalize(double (&matrix)[3][3], double (&vectors)[3][3]) {
    for (unsigned iteration = 0; iteration < 32; ++iteration) {
        size_t p = 0;
        size_t q = 1;
        for (size_t row = 0; row < 3; ++row) {
            for (size_t col = row + 1; col < 3; ++col) {
                if (std::fabs(matrix[row][col]) > std::fabs(matrix[p][q])) {
                    p = row;
                    q = col;
                }
            }
        }
        const double cross = matrix[p][q];
        const double scale = std::max({std::fabs(matrix[0][0]), std::fabs(matrix[1][1]), std::fabs(matrix[2][2])});
        if (std::fabs(cross) <= scale * 1e-12) return true;

        const double a = matrix[p][p];
        const double d = matrix[q][q];
        const double angle = 0.5 * std::atan2(2.0 * cross, d - a);
        const double c = std::cos(angle);
        const double s = std::sin(angle);
        matrix[p][p] = c * c * a - 2.0 * c * s * cross + s * s * d;
        matrix[q][q] = s * s * a + 2.0 * c * s * cross + c * c * d;
        matrix[p][q] = matrix[q][p] = 0.0;
        for (size_t axis = 0; axis < 3; ++axis) {
            if (axis != p && axis != q) {
                const double oldP = matrix[axis][p];
                const double oldQ = matrix[axis][q];
                matrix[axis][p] = matrix[p][axis] = c * oldP - s * oldQ;
                matrix[axis][q] = matrix[q][axis] = s * oldP + c * oldQ;
            }
            const double oldP = vectors[axis][p];
            const double oldQ = vectors[axis][q];
            vectors[axis][p] = c * oldP - s * oldQ;
            vectors[axis][q] = s * oldP + c * oldQ;
        }
    }
    return false;
}
}

CalibrationCapture::MagSolveStatus CalibrationCapture::solveMagnetometerQr(const MagFitInput& input, MagModel& model) {
    constexpr size_t columns = 9;
    double origin[3]{};
    double totalWeight = 0.0;
    double squaredSpread = 0.0;
    for (size_t i = 0; i < input.count(); ++i) {
        const auto sample = input.sample(i);
        if (sample.weight == 0.0f) continue;
        totalWeight += sample.weight;
        for (size_t axis = 0; axis < 3; ++axis) {
            const double delta = sample.fieldUt.array[axis] - origin[axis];
            origin[axis] += sample.weight * delta / totalWeight;
            squaredSpread += sample.weight * delta * (sample.fieldUt.array[axis] - origin[axis]);
        }
    }
    if (!(squaredSpread > 0.0)) return MagSolveStatus::IllConditioned;
    const double scale = std::sqrt(squaredSpread / totalWeight);

    IncrementalQr<columns> qr;
    for (size_t i = 0; i < input.count(); ++i) {
        const auto sample = input.sample(i);
        const double x = (sample.fieldUt.axis.x - origin[0]) / scale;
        const double y = (sample.fieldUt.axis.y - origin[1]) / scale;
        const double z = (sample.fieldUt.axis.z - origin[2]) / scale;
        qr.add({x * x, y * y, z * z, 2.0 * x * y, 2.0 * x * z, 2.0 * y * z, x, y, z}, 1.0, sample.weight);
    }
    double coefficients[columns];
    if (!qr.solve(coefficients, model.condition) || model.condition > kMaxFitCondition) {
        return MagSolveStatus::IllConditioned;
    }

    double shape[3][3] = {{coefficients[0], coefficients[3], coefficients[4]},
                          {coefficients[3], coefficients[1], coefficients[5]},
                          {coefficients[4], coefficients[5], coefficients[2]}};
    double vectors[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    if (!diagonalize(shape, vectors)) return MagSolveStatus::InvalidModel;
    double center[3]{};
    double level = 1.0;
    for (size_t axis = 0; axis < 3; ++axis) {
        const double eigenvalue = shape[axis][axis];
        if (!std::isfinite(eigenvalue) || eigenvalue <= 0.0) return MagSolveStatus::InvalidModel;
        double projectedLinear = 0.0;
        for (size_t row = 0; row < 3; ++row) projectedLinear += vectors[row][axis] * coefficients[row + 6];
        const double projectedCenter = -0.5 * projectedLinear / eigenvalue;
        for (size_t row = 0; row < 3; ++row) center[row] += vectors[row][axis] * projectedCenter;
        level -= 0.5 * projectedLinear * projectedCenter;
    }

    // The field strength is unknown. Preserve the fitted ellipsoid's volume (det(softIron) = 1).
    const double geometricMean = std::cbrt(shape[0][0] * shape[1][1] * shape[2][2]);
    model.fieldUt = scale * std::sqrt(level / geometricMean);
    if (!std::isfinite(model.fieldUt) || model.fieldUt <= 0.0f) return MagSolveStatus::InvalidModel;
    double gains[3];
    for (size_t axis = 0; axis < 3; ++axis) gains[axis] = std::sqrt(shape[axis][axis] / geometricMean);
    for (size_t row = 0; row < 3; ++row) {
        model.hardIronUt.array[row] = origin[row] + scale * center[row];
        if (!std::isfinite(model.hardIronUt.array[row])) return MagSolveStatus::InvalidModel;
        for (size_t col = row; col < 3; ++col) {
            double correction = 0.0;
            for (size_t axis = 0; axis < 3; ++axis) {
                correction += vectors[row][axis] * gains[axis] * vectors[col][axis];
            }
            const float entry = static_cast<float>(correction);
            if (!std::isfinite(entry)) return MagSolveStatus::InvalidModel;
            model.softIron.array[3 * row + col] = model.softIron.array[3 * col + row] = entry;
        }
    }
    return MagSolveStatus::Solved;
}

CalibrationCapture::MagFitSample CalibrationCapture::MagFitInput::sample(size_t index) const {
    const Row& row = capture_.rows_[index];
    float weight = 1.0f;
    if (provisional_) {
        const float deviation = std::fabs(radialResidual(*provisional_, row.mag) - residualCenterUt_);
        if (deviation > residualLimitUt_) weight = residualLimitUt_ / deviation;
    }
    return {row.mag, row.magUs, weight};
}

CalibrationCapture::MagFitResult CalibrationCapture::fitMagnetometer(MagSolver solve) const {
    MagFitResult result;
    if (!pendingSave()) return result;

    // record() already checked freshness, duplicate timestamps, and finiteness.
    // Use every captured field, including those recorded while turning.
    result.samples = count_;
    if (count_ < kMinSamples) {
        result.status = MagFitStatus::TooFewSamples;
        return result;
    }
    result.status = MagFitStatus::AwaitingSolver;
    if (!solve) return result;

    MagFitInput input(*this);
    const auto solvePass = [&](MagModel& model) {
        const auto status = solve(input, model);
        result.condition = model.condition;
        switch (status) {
            case MagSolveStatus::IllConditioned: return MagFitStatus::IllConditioned;
            case MagSolveStatus::InvalidModel: return MagFitStatus::InvalidModel;
            case MagSolveStatus::Failed: return MagFitStatus::SolverFailed;
            case MagSolveStatus::Solved: break;
        }
        return std::isfinite(model.fieldUt) && model.fieldUt > 0.0f
                   ? MagFitStatus::Ready
                   : MagFitStatus::InvalidModel;
    };

    MagModel provisional;
    result.status = solvePass(provisional);
    if (result.status != MagFitStatus::Ready) return result;

    {
        // Reuse one buffer for the median residual and median absolute deviation.
        std::unique_ptr<float[]> residuals(new (std::nothrow) float[count_]);
        if (!residuals) {
            result.status = MagFitStatus::OutOfMemory;
            return result;
        }
        for (size_t i = 0; i < count_; ++i) {
            residuals[i] = radialResidual(provisional, rows_[i].mag);
            if (!std::isfinite(residuals[i])) {
                result.status = MagFitStatus::InvalidModel;
                return result;
            }
        }
        input.residualCenterUt_ = median(residuals.get(), count_);
        for (size_t i = 0; i < count_; ++i) {
            residuals[i] = std::fabs(residuals[i] - input.residualCenterUt_);
        }
        const float sigma = kMadToSigma * median(residuals.get(), count_);
        input.residualLimitUt_ = std::max(kResidualLimitSigma * sigma,
                                          kResidualFloorFraction * provisional.fieldUt);
        input.provisional_ = &provisional;
    }

    uint32_t runStartUs = 0;
    bool inOutlierRun = false;
    bool disturbed = false;
    for (size_t i = 0; i < count_; ++i) {
        const auto sample = input.sample(i);
        if (sample.weight >= 1.0f) {
            inOutlierRun = false;
            continue;
        }
        ++result.downweighted;
        if (!inOutlierRun || sample.timeUs - rows_[i - 1].magUs > kMaxConsecutiveGapUs) {
            runStartUs = sample.timeUs;
            inOutlierRun = true;
        }
        if (sample.timeUs - runStartUs >= kDisturbanceUs) disturbed = true;
    }
    if (disturbed) {
        result.status = MagFitStatus::Disturbed;
        return result;
    }

    MagModel refined;
    result.status = solvePass(refined);
    if (result.status != MagFitStatus::Ready) return result;

    double sumSquared = 0.0;
    float peakUt = 0.0f;
    uint8_t octants = 0;
    for (size_t i = 0; i < count_; ++i) {
        const auto corrected = correctedField(refined, rows_[i].mag);
        const float residual = FusionVectorNorm(corrected) - refined.fieldUt;
        if (!std::isfinite(residual)) {
            result.status = MagFitStatus::InvalidModel;
            return result;
        }
        sumSquared += static_cast<double>(residual) * residual;
        peakUt = std::max(peakUt, std::fabs(residual));
        if (input.sample(i).weight >= 1.0f) {
            const unsigned octant = (corrected.axis.x < 0.0f) | ((corrected.axis.y < 0.0f) << 1) |
                                    ((corrected.axis.z < 0.0f) << 2);
            octants |= 1u << octant;
        }
    }
    result.octantMask = octants;
    result.rmsUt = static_cast<float>(std::sqrt(sumSquared / count_));
    result.peakUt = peakUt;
    result.volumePreservingFieldUt = refined.fieldUt;
    if (calibrationReference_.magneticUt > 0.0f) {
        // The ellipsoid leaves one overall gain undetermined. Set it from WMM after the robust fit.
        const float scale = calibrationReference_.magneticUt / refined.fieldUt;
        if (!std::isfinite(scale) || scale <= 0.0f) {
            result.status = MagFitStatus::InvalidModel;
            return result;
        }
        for (float& value : refined.softIron.array) {
            value *= scale;
            if (!std::isfinite(value)) {
                result.status = MagFitStatus::InvalidModel;
                return result;
            }
        }
        refined.fieldUt = calibrationReference_.magneticUt;
        result.rmsUt *= scale;
        result.peakUt *= scale;
    }
    result.model = refined;
    return result;
}
