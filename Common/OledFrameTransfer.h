#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace MediBrickPanel {

// SSD1306 horizontal addressing. One bus transaction per call so acquisition
// can run between the address command and each burst of pixel data.
class OledFrameTransfer {
public:
    enum class Step { Idle, Sent, Failed };
    static constexpr size_t kWidth = 128;
    static constexpr size_t kPages = 4;
    static constexpr size_t kBytes = kWidth * kPages;

    uint32_t transferredBytes() const { return transferredBytes_; }
    bool pending() const { return planning_ || range_ < rangeCount_; }
    void queue() { planning_ = true; }
    void cancel() { planning_ = false; range_ = rangeCount_; }
    void invalidate() { known_ = false; cancel(); }

    template <typename Send>
    Step service(const uint8_t* desired, size_t burstBytes, Send send) {
        if (planning_) plan(desired, burstBytes);
        if (!pending()) return Step::Idle;
        const auto& range = ranges_[range_];
        if (addressPending_) {
            const uint8_t window[] = {
                0x21, static_cast<uint8_t>(range.first % kWidth), static_cast<uint8_t>((range.end - 1) % kWidth),
                0x22, static_cast<uint8_t>(range.first / kWidth), static_cast<uint8_t>((range.end - 1) / kWidth)
            };
            if (!send(0x00, window, sizeof window)) return failed();
            transferredBytes_ += sizeof window + 2; // I²C device address and OLED control byte.
            addressPending_ = false;
            return Step::Sent;
        }

        const size_t count = std::min(burstBytes, range.end - offset_);
        if (!send(0x40, desired + offset_, count)) return failed();
        transferredBytes_ += count + 2;
        std::memcpy(sent_ + offset_, desired + offset_, count);
        offset_ += count;
        if (offset_ == range.end) {
            if (++range_ == rangeCount_) known_ = true;
            else beginRange();
        }
        return Step::Sent;
    }

private:
    struct Range { size_t first, end; };

    static size_t cost(size_t length, size_t burstBytes) {
        // Six window bytes, address and control bytes, and two overhead bytes
        // per separate data burst. Wire timing is qualified on each brick.
        return 8 + length + 2 * ((length + burstBytes - 1) / burstBytes);
    }

    void plan(const uint8_t* desired, size_t burstBytes) {
        planning_ = false;
        range_ = rangeCount_ = 0;
        size_t partialCost = 0;
        if (known_) {
            for (size_t page = 0; page < kPages; ++page) {
                size_t first = page * kWidth;
                size_t end = first + kWidth;
                while (first < end && desired[first] == sent_[first]) ++first;
                if (first == end) continue;
                while (desired[end - 1] == sent_[end - 1]) --end;
                ranges_[rangeCount_++] = {first, end};
                partialCost += cost(end - first, burstBytes);
            }
        }
        if (!known_ || partialCost >= cost(kBytes, burstBytes)) {
            ranges_[0] = {0, kBytes};
            rangeCount_ = 1;
        }
        if (rangeCount_) beginRange();
    }

    void beginRange() {
        offset_ = ranges_[range_].first;
        addressPending_ = true;
    }

    Step failed() {
        invalidate();
        return Step::Failed;
    }

    uint32_t transferredBytes_ = 0;
    uint8_t sent_[kBytes]{};
    Range ranges_[kPages]{};
    size_t range_ = 0;
    size_t rangeCount_ = 0;
    size_t offset_ = 0;
    bool addressPending_ = false;
    bool planning_ = false;
    bool known_ = false;
};

} // namespace MediBrickPanel
