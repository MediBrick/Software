#include "CalibrationCapture.h"

#include <FFat.h>
#include <SPIFFS.h>
#include <esp_partition.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <new>

namespace {
constexpr char kHeader[] = "acc_time_us,ax_g,ay_g,az_g,mag_time_us,mx_uT,my_uT,mz_uT\n";
constexpr char kPath[] = "/activity-calibration.csv";
constexpr char kTemporary[] = "/activity-calibration.tmp";
constexpr char kPrevious[] = "/activity-calibration.prev";
constexpr CalibrationCapture::Pose kPoses[] = {
    {"Start flat with TOP up and FRONT pointing away from you.",
     "TOP up, FRONT away", "", "TOP up, FRONT away"},
    {"Keep TOP up. Turn 90 degrees clockwise as viewed from above.",
     "Keep TOP up", "90 deg CW from above", "TOP up, 1st turn"},
    {"Keep TOP up. Turn another 90 degrees clockwise as viewed from above.",
     "Keep TOP up", "Turn 90 deg CW again", "TOP up, 2nd turn"},
    {"Lift the FRONT-RIGHT corner about 45 degrees.",
     "Lift front-right", "corner about 45 deg", "Front-right up"},
    {"Tip the brick so FRONT faces straight up.",
     "Tip brick", "FRONT faces up", "FRONT up"},
    {"Continue the same rotation until BOTTOM faces up.",
     "Continue same pitch", "BOTTOM faces up", "BOTTOM up"},
    {"Continue the same rotation until BACK faces up.",
     "Continue same pitch", "BACK faces up", "BACK up"},
    {"Continue the same rotation until TOP faces up again.",
     "Continue same pitch", "TOP faces up again", "TOP up"},
    {"Roll the brick so RIGHT faces up.",
     "Roll brick", "RIGHT faces up", "RIGHT up"},
    {"Continue the same roll until BOTTOM faces up.",
     "Continue same roll", "BOTTOM faces up", "BOTTOM up"},
    {"Continue the same roll until LEFT faces up.",
     "Continue same roll", "LEFT faces up", "LEFT up"},
    {"Return TOP up, then lift the BACK-LEFT corner about 45 degrees.",
     "TOP up, then lift", "back-left ~45 deg", "Back-left up"},
};
static_assert(sizeof(kPoses) / sizeof(kPoses[0]) == CalibrationCapture::kStepCount);

bool erased(const esp_partition_t* partition) {
    uint8_t block[512];
    for (size_t offset = 0; offset < partition->size; offset += sizeof(block)) {
        const size_t length = std::min(sizeof(block), static_cast<size_t>(partition->size) - offset);
        if (esp_partition_read_raw(partition, offset, block, length) != ESP_OK) return false;
        for (size_t i = 0; i < length; ++i) {
            if (block[i] != 0xFF) return false;
        }
    }
    return true;
}
}

const char* CalibrationCapture::start(uint32_t nowUs) {
    return start(nowUs, {});
}

const char* CalibrationCapture::start(uint32_t nowUs, CalibrationReference gravity) {
    if (recording_ || exporting_) return "Calibration capture or export is already active.";
    if (pendingSave()) return "An unsaved capture is in RAM. Use Ce to export, Cw to retry, or C0 to discard.";
    rows_.reset(new (std::nothrow) Row[kCapacity]);
    if (!rows_) return "Not enough RAM for the 96000-byte capture.";
    startedUs_ = nowUs;
    count_ = 0;
    accelSelection_ = {};
    accelFitResult_ = {};
    calibrationReference_ = gravity;
    magFitResult_ = {};
    recording_ = true;
    return nullptr;
}

void CalibrationCapture::record(const SensorAcquisition& acquisition) {
    if (!recording_) return;
    const auto& imu = acquisition.lastImuSample();
    const uint32_t elapsed = imu.timestampUs - startedUs_;
    if (elapsed >= kDurationUs) return;
    const uint32_t slot = elapsed / kRowPeriodUs;
    if (count_ && slot <= lastSlot_) return;

    FusionVector field;
    const auto* mag = acquisition.magneticAt(imu.timestampUs, &field);
    if (!mag || mag->timestampUs - startedUs_ >= kDurationUs ||
        (count_ && mag->timestampUs == rows_[count_ - 1].magUs)) return;
    for (size_t axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(imu.nativeAccelG.array[axis]) || !std::isfinite(field.array[axis])) return;
    }
    rows_[count_++] = {imu.timestampUs, mag->timestampUs, imu.nativeAccelG, field};
    lastSlot_ = slot;
}

bool CalibrationCapture::finishIfDue(uint32_t nowUs, MagSolver solveMag) {
    if (!recording_ || nowUs - startedUs_ < kDurationUs) return false;
    recording_ = false;
    if (count_) {
        selectAccelPoses();
        accelFitResult_ = fitAccelerometer();
        magFitResult_ = fitMagnetometer(solveMag);
    } else {
        rows_.reset();
    }
    return true;
}

void CalibrationCapture::discard() {
    if (exporting_) return;
    recording_ = false;
    rows_.reset();
    count_ = 0;
    accelSelection_ = {};
    accelFitResult_ = {};
    magFitResult_ = {};
}

uint32_t CalibrationCapture::remainingSeconds(uint32_t nowUs) const {
    const uint32_t elapsed = nowUs - startedUs_;
    return recording_ && elapsed < kDurationUs ? (kDurationUs - elapsed + 999999) / 1000000 : 0;
}

CalibrationCapture::Guide CalibrationCapture::guide(uint32_t nowUs) const {
    const uint32_t elapsed = nowUs - startedUs_;
    if (!recording_ || elapsed >= kDurationUs) return {};
    const uint32_t index = elapsed / kStepUs;
    return {&kPoses[index], static_cast<uint8_t>(index + 1), index == 0 || elapsed % kStepUs >= kHoldOffsetUs};
}

CalibrationCapture::StorageState CalibrationCapture::mount(bool allowBlankInitialization) {
    if (fs_) return StorageState::Mounted;

    StorageState state = StorageState::Missing;
    const auto tryMount = [&](const esp_partition_t* partition, auto& filesystem) {
        if (!partition || fs_) return;
        const bool blank = erased(partition);
        if (blank && !allowBlankInitialization) {
            if (state == StorageState::Missing) state = StorageState::Blank;
            return;
        }
        // Enable format-on-failure only after verifying the whole partition is erased.
        if (filesystem.begin(blank)) {
            fs_ = &filesystem;
            state = StorageState::Mounted;
        } else {
            state = StorageState::Unavailable;
        }
    };

    const auto* fat = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT, "ffat");
    tryMount(fat, FFat);
    const auto* spiffs = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
    tryMount(spiffs, SPIFFS);
    return state;
}

int CalibrationCapture::formatRow(char* dest, size_t capacity, const Row& row) {
    return snprintf(dest, capacity, "%lu,%.9g,%.9g,%.9g,%lu,%.9g,%.9g,%.9g\n",
                    static_cast<unsigned long>(row.accelUs), row.accel.axis.x, row.accel.axis.y, row.accel.axis.z,
                    static_cast<unsigned long>(row.magUs), row.mag.axis.x, row.mag.axis.y, row.mag.axis.z);
}

const char* CalibrationCapture::save() {
    if (exporting_ || !pendingSave()) return "No completed RAM capture available to save.";
    if (mount(true) != StorageState::Mounted) return "Filesystem unavailable. Capture is still in RAM.";
    {
        File file = fs_->open(kTemporary, FILE_WRITE);
        if (!file) return "Could not open the temporary capture file. Capture is still in RAM.";
        char block[1024];
        size_t used = sizeof(kHeader) - 1;
        size_t bytesWritten = 0;
        memcpy(block, kHeader, used);
        for (size_t i = 0; i < count_; ++i) {
            char row[160];
            const int length = formatRow(row, sizeof(row), rows_[i]);
            if (length <= 0 || static_cast<size_t>(length) >= sizeof(row)) return "Could not format a capture row.";
            if (used + length > sizeof(block)) {
                if (file.write(reinterpret_cast<const uint8_t*>(block), used) != used) {
                    return "Filesystem write failed. Capture is still in RAM.";
                }
                bytesWritten += used;
                used = 0;
            }
            memcpy(block + used, row, length);
            used += length;
        }
        if (file.write(reinterpret_cast<const uint8_t*>(block), used) != used) {
            return "Filesystem write failed. Capture is still in RAM.";
        }
        file.close();
        File check = fs_->open(kTemporary, FILE_READ);
        if (!check || check.size() != bytesWritten + used) return "Capture file size check failed. Capture is still in RAM.";
    }
    if (fs_->exists(kPath)) {
        if ((fs_->exists(kPrevious) && !fs_->remove(kPrevious)) || !fs_->rename(kPath, kPrevious)) {
            return "Could not preserve the previous capture. New capture is still in RAM.";
        }
    }
    if (!fs_->rename(kTemporary, kPath)) return "Could not finalize the capture file. Capture is still in RAM.";
    rows_.reset();
    return nullptr;
}

const char* CalibrationCapture::startExport() {
    if (recording_ || exporting_) return "Calibration capture or export is already active.";
    if (!pendingSave()) {
        switch (mount(false)) {
            case StorageState::Blank: return "Calibration storage is blank. Use C1 to record a capture.";
            case StorageState::Missing: return "No SPIFFS or FFat calibration partition found.";
            case StorageState::Unavailable: return "Calibration filesystem could not be mounted.";
            case StorageState::Mounted: break;
        }
        const char* path = fs_->exists(kPath) ? kPath : kPrevious;
        if (!fs_->exists(path)) return "No saved calibration capture found. Use C1 to record one.";
        exportFile_ = fs_->open(path, FILE_READ);
        if (!exportFile_) return "Could not open the saved calibration capture.";
    }
    exportIndex_ = 0;
    exportHeader_ = false;
    exporting_ = true;
    return nullptr;
}

size_t CalibrationCapture::readExport(char* dest, size_t capacity) {
    if (exportFile_) return exportFile_.read(reinterpret_cast<uint8_t*>(dest), capacity);
    if (!exportHeader_) {
        if (capacity < sizeof(kHeader) - 1) return 0;
        memcpy(dest, kHeader, sizeof(kHeader) - 1);
        exportHeader_ = true;
        return sizeof(kHeader) - 1;
    }
    if (exportIndex_ >= count_) return 0;
    const int length = formatRow(dest, capacity, rows_[exportIndex_]);
    if (length <= 0 || static_cast<size_t>(length) >= capacity) return 0;
    ++exportIndex_;
    return length;
}

bool CalibrationCapture::exportComplete() const {
    return exportFile_ ? exportFile_.position() == exportFile_.size() : exportIndex_ == count_;
}

void CalibrationCapture::endExport() {
    exportFile_.close();
    exporting_ = false;
}
