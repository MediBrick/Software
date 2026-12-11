#include "CalibrationCapture.h"
#include "IncrementalQr.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr uint32_t kSettleUs = 1000000;
constexpr uint32_t kWindowUs = 1000000;
constexpr uint32_t kMinSpanUs = 600000;
constexpr uint32_t kMaxGapUs = 200000;
constexpr size_t kMinSamples = 10;
constexpr float kMaxRmsG = 0.015f;
constexpr float kMaxPeakG = 0.035f;
constexpr float kDuplicateCosine = 0.98480775f;  // 10 degrees.
constexpr float kFaceCosine = 0.86602540f;       // 30 degrees.
}

CalibrationCapture::AccelPose CalibrationCapture::evaluateAccelWindow(size_t begin, size_t end, uint8_t step) const {
    const size_t samples = end - begin;
    if (samples < kMinSamples) return {};

    const uint32_t span = rows_[end - 1].accelUs - rows_[begin].accelUs;
    if (span < kMinSpanUs) return {};

    FusionVector mean{};
    for (size_t i = begin; i < end; ++i) {
        if (i > begin && rows_[i].accelUs - rows_[i - 1].accelUs > kMaxGapUs) return {};
        mean = FusionVectorAdd(mean, rows_[i].accel);
    }
    mean = FusionVectorScale(mean, 1.0f / samples);

    // A vanishing vector has no usable direction. Otherwise check variation around its own mean.
    if (FusionVectorNormSquared(mean) <= kMaxRmsG * kMaxRmsG) return {};
    float sumSquared = 0.0f;
    for (size_t i = begin; i < end; ++i) {
        const float deviationSquared = FusionVectorNormSquared(FusionVectorSubtract(rows_[i].accel, mean));
        if (deviationSquared > kMaxPeakG * kMaxPeakG) return {};
        sumSquared += deviationSquared;
    }
    const float rms = std::sqrt(sumSquared / samples);
    if (rms > kMaxRmsG) return {};

    return {mean, rows_[begin].accelUs + span / 2, rms, static_cast<uint16_t>(samples), step};
}

void CalibrationCapture::selectAccelPoses() {
    AccelPose candidates[kStepCount];
    size_t candidateCount = 0;
    size_t row = 0;
    for (uint8_t step = 0; step < kStepCount; ++step) {
        const uint32_t holdStart = step * kStepUs + (step == 0 ? 0 : kHoldOffsetUs);
        const uint32_t holdEnd = (step + 1) * kStepUs;
        AccelPose best;
        for (uint32_t start = holdStart + kSettleUs; start + kWindowUs <= holdEnd; start += kWindowUs) {
            while (row < count_ && rows_[row].accelUs - startedUs_ < start) ++row;
            const size_t begin = row;
            while (row < count_ && rows_[row].accelUs - startedUs_ < start + kWindowUs) ++row;
            const auto pose = evaluateAccelWindow(begin, row, step + 1);
            if (pose.samples && (!best.samples || pose.rmsG < best.rmsG)) best = pose;
        }
        if (best.samples) {
            auto* end = candidates + candidateCount;
            auto* position = std::upper_bound(candidates, end, best.rmsG, [](float rms, const AccelPose& pose) {
                return rms < pose.rmsG;
            });
            std::move_backward(position, end, end + 1);
            *position = best;
            ++candidateCount;
        }
    }

    // Consider the quietest holds first so repeated directions get one equally weighted fit row.
    accelSelection_.usableHolds = static_cast<uint8_t>(candidateCount);
    for (size_t i = 0; i < candidateCount; ++i) {
        const auto& pose = candidates[i];
        const float norm = FusionVectorNorm(pose.meanG);
        bool duplicate = false;
        for (uint8_t j = 0; j < accelSelection_.count; ++j) {
            const FusionVector selected = accelSelection_.poses[j].meanG;
            if (FusionVectorDot(pose.meanG, selected) >= kDuplicateCosine * norm * FusionVectorNorm(selected)) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) continue;
        accelSelection_.poses[accelSelection_.count++] = pose;
        for (uint8_t axis = 0; axis < 3; ++axis) {
            const float component = pose.meanG.array[axis];
            if (std::fabs(component) >= kFaceCosine * norm) {
                accelSelection_.faceMask |= 1u << (2 * axis + (component < 0.0f));
            }
        }
    }
}

CalibrationCapture::AccelFitResult CalibrationCapture::fitAccelerometer() const {
    AccelFitResult result;
    constexpr size_t columns = 6;
    const auto& selected = accelSelection_;
    if (selected.count < columns) return result;

    // Express readings relative to an origin inside the sampled ellipsoid.
    double origin[3]{};
    for (uint8_t i = 0; i < selected.count; ++i) {
        for (size_t axis = 0; axis < 3; ++axis) origin[axis] += selected.poses[i].meanG.array[axis];
    }
    for (double& component : origin) component /= selected.count;

    IncrementalQr<columns> qr;
    for (uint8_t i = 0; i < selected.count; ++i) {
        const auto& mean = selected.poses[i].meanG.axis;
        const double x = mean.x - origin[0];
        const double y = mean.y - origin[1];
        const double z = mean.z - origin[2];
        qr.add({x * x, y * y, z * z, x, y, z}, 1.0);
    }

    double coefficients[columns];
    if (!qr.solve(coefficients, result.condition) || result.condition > kMaxFitCondition) {
        result.status = AccelFitStatus::IllConditioned;
        return result;
    }
    result.status = AccelFitStatus::InvalidModel;
    double center[3];
    double level = 1.0;
    for (size_t axis = 0; axis < 3; ++axis) {
        if (!(coefficients[axis] > 0.0)) return result;
        center[axis] = -0.5 * coefficients[axis + 3] / coefficients[axis];
        level -= 0.5 * coefficients[axis + 3] * center[axis];
    }
    if (!std::isfinite(level) || level <= 0.0) return result;
    const float targetG = calibrationReference_.mps2 / UUtzinger_Motion::kStandardGravity;
    for (size_t axis = 0; axis < 3; ++axis) {
        result.offsetG.array[axis] = origin[axis] + center[axis];
        result.sensitivity.array[axis] = targetG * std::sqrt(coefficients[axis] / level);
        if (!std::isfinite(result.offsetG.array[axis]) || !std::isfinite(result.sensitivity.array[axis]) ||
            result.sensitivity.array[axis] <= 0.0f) return result;
    }

    double squaredResiduals = 0.0;
    for (uint8_t i = 0; i < selected.count; ++i) {
        const auto centered = FusionVectorSubtract(selected.poses[i].meanG, result.offsetG);
        const float error = FusionVectorNorm(FusionVectorHadamard(centered, result.sensitivity)) - targetG;
        if (!std::isfinite(error)) return result;
        squaredResiduals += static_cast<double>(error) * error;
        result.peakG = std::max(result.peakG, std::fabs(error));
    }
    result.rmsG = std::sqrt(squaredResiduals / selected.count);
    result.status = AccelFitStatus::Ready;
    return result;
}
