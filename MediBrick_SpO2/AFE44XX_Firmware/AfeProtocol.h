#pragma once

#include <Arduino.h>
#include <RingBuffer.h>
#include <cstdarg>
#include <cstdio>
#include "AfePulse.h"

using AfeOutput = RingBuffer<char, 8192>;

constexpr uint8_t kLastMeasurementMode = 3;

inline const char* opticalHeader(uint8_t mode) {
    switch (mode) {
        case 1: return "time_us,ir_counts,red_counts,ir_ambient_counts,red_ambient_counts,ir_raw_counts,red_raw_counts";
        case 2: return "time_us,ir_counts,red_counts,ac_dc_ir,ac_dc_red";
        case 3: return "time_us,ir_counts,red_counts,ac_dc_ir,ac_dc_red,beat_interval_us";
        default: return nullptr;
    }
}

inline int formatOpticalRow(char* row, size_t size, uint8_t mode, uint32_t stamp, int32_t ir, int32_t red,
                            int32_t ambientIr, int32_t ambientRed, int32_t rawIr, int32_t rawRed,
                            const AfeBeatResult* beat) {
    const auto time = static_cast<unsigned long>(stamp);
    if (mode == 1) return snprintf(row, size, "%lu,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
        time, long(ir), long(red), long(ambientIr), long(ambientRed), long(rawIr), long(rawRed));
    if (!beat) return snprintf(row, size, "%lu,%ld,%ld\r\n", time, long(ir), long(red));
    if (mode == 2) return snprintf(row, size, "%lu,%ld,%ld,%.8f,%.8f\r\n",
        time, long(ir), long(red), static_cast<double>(beat->irRatio), static_cast<double>(beat->redRatio));
    return snprintf(row, size, "%lu,%ld,%ld,%.8f,%.8f,%lu\r\n", time, long(ir), long(red),
        static_cast<double>(beat->irRatio), static_cast<double>(beat->redRatio),
        static_cast<unsigned long>(beat->intervalUs));
}

// Driver diagnostics and command replies have independent sinks. Diagnostics
// are queued as complete lines and drained onto USB by the foreground only.
class AfeDiagnostics : public Print {
public:
    size_t write(uint8_t byte) override { return write(&byte, 1); }

    size_t write(const uint8_t* bytes, size_t count) override {
        portENTER_CRITICAL(&lock_);
        for (size_t i = 0; i < count; ++i) {
            if (bytes[i] == '\r') continue;
            if (bytes[i] == '\n') {
                if (!overflow_) {
                    line_.text[used_++] = '\r';
                    line_.text[used_++] = '\n';
                    line_.length = used_;
                    if (!lines_.push(line_)) ++lost_;
                } else ++lost_;
                used_ = 4;
                overflow_ = false;
            } else if (used_ < sizeof line_.text - 2) {
                line_.text[used_++] = static_cast<char>(bytes[i]);
            } else overflow_ = true;
        }
        portEXIT_CRITICAL(&lock_);
        return count;
    }

    void drain(AfeOutput& target) {
        Line next;
        if (target.capacity() - target.available() < 5888 + sizeof next.text) return;
        portENTER_CRITICAL(&lock_);
        const bool haveLine = lines_.pop(next) != 0;
        portEXIT_CRITICAL(&lock_);
        if (haveLine) target.push(next.text, next.length);
    }

    void reset() {
        portENTER_CRITICAL(&lock_);
        lines_.clear();
        used_ = 4;
        overflow_ = false;
        portEXIT_CRITICAL(&lock_);
    }

    uint32_t lost() {
        portENTER_CRITICAL(&lock_);
        const uint32_t count = lost_;
        portEXIT_CRITICAL(&lock_);
        return count;
    }

private:
    struct Line { char text[272] = "[#] "; size_t length = 0; };
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    RingBuffer<Line, 8> lines_;
    Line line_;
    size_t used_ = 4;
    bool overflow_ = false;
    uint32_t lost_ = 0;
};

class AfeReply : public Print {
public:
    size_t write(uint8_t value) override {
        if (value == '\r') return 1;
        if (lineStart_) {
            if (!append(prefix_, strlen(prefix_))) return 0;
            lineStart_ = false;
        }
        if (value == '\n') {
            lineStart_ = true;
            return append("\r\n", 2) ? 1 : 0;
        }
        const char character = static_cast<char>(value);
        return append(&character, 1) ? 1 : 0;
    }

    void setPrefix(const char* prefix) { prefix_ = prefix; }
    void reset() { used_ = 0; overflow_ = false; lineStart_ = true; prefix_ = "[#] "; }
    bool enqueue(AfeOutput& target) {
        if (!lineStart_) write('\n');
        if (overflow_ || target.capacity() - target.available() < used_) return false;
        return !used_ || target.push(bytes_, used_) == used_;
    }

private:
    bool append(const char* bytes, size_t size) {
        if (overflow_ || size > sizeof bytes_ - used_) {
            overflow_ = true;
            return false;
        }
        memcpy(bytes_ + used_, bytes, size);
        used_ += size;
        return true;
    }

    const char* prefix_ = "[#] ";
    char bytes_[5888]{};
    size_t used_ = 0;
    bool overflow_ = false;
    bool lineStart_ = true;
};
