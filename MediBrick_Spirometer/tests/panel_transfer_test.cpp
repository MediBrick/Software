#include "../../Common/OledFrameTransfer.h"

#include <array>
#include <cassert>
#include <functional>

using MediBrickPanel::OledFrameTransfer;
using Frame = std::array<uint8_t, OledFrameTransfer::kBytes>;
using Step = OledFrameTransfer::Step;

struct Display {
    Frame pixels{};
    size_t column = 0, firstColumn = 0, lastColumn = 0, page = 0, lastPage = 0;
    size_t commands = 0, dataBytes = 0;
    bool failNextData = false;

    bool operator()(uint8_t control, const uint8_t* bytes, size_t count) {
        if (control == 0) {
            assert(count == 6 && bytes[0] == 0x21 && bytes[3] == 0x22);
            column = firstColumn = bytes[1];
            lastColumn = bytes[2];
            page = bytes[4];
            lastPage = bytes[5];
            ++commands;
            return true;
        }
        assert(control == 0x40);
        for (size_t i = 0; i < count; ++i) {
            pixels.at(page * OledFrameTransfer::kWidth + column) = bytes[i];
            if (++column > lastColumn) {
                column = firstColumn;
                if (++page > lastPage) page = 0;
            }
            if (failNextData) { // Simulate an error after a partial data write.
                failNextData = false;
                return false;
            }
        }
        dataBytes += count;
        return true;
    }
};

void drain(OledFrameTransfer& transfer, Display& display, const Frame& desired, size_t burst) {
    unsigned passes = 0;
    while (transfer.pending()) {
        unsigned writes = 0;
        const auto step = transfer.service(desired.data(), burst,
            [&](uint8_t control, const uint8_t* bytes, size_t count) {
                assert(++writes == 1);
                if (control == 0x40) assert(count <= burst);
                return display(control, bytes, count);
            });
        assert(step != Step::Failed && ++passes < 200);
    }
    assert(display.pixels == desired);
}

int main() {
    OledFrameTransfer transfer;
    Display display;
    Frame desired{};
    desired.fill(0x55);
    transfer.queue();
    drain(transfer, display, desired, 6);
    assert(display.commands == 1 && display.dataBytes == desired.size());

    const auto initialTraffic = transfer.transferredBytes();
    transfer.queue();
    drain(transfer, display, desired, 6);
    assert(transfer.transferredBytes() == initialTraffic);

    desired[127] = 0x20;
    desired[128] = 0x01;
    transfer.queue();
    drain(transfer, display, desired, 6);
    assert(display.commands == 3 && display.dataBytes == desired.size() + 2);

    desired[510] = 0xab;
    transfer.queue();
    assert(transfer.service(desired.data(), 12, std::ref(display)) == Step::Sent);
    desired[510] = 0x55; // New page replaces the frame after the address write.
    desired[3] = 0xdd;
    transfer.queue();
    drain(transfer, display, desired, 6);

    desired[4] = 0xdc;
    transfer.queue();
    assert(transfer.service(desired.data(), 12, std::ref(display)) == Step::Sent);
    display.failNextData = true;
    assert(transfer.service(desired.data(), 6, std::ref(display)) == Step::Failed);
    assert(!transfer.pending());
    auto previousBytes = display.dataBytes;
    transfer.queue();
    drain(transfer, display, desired, 6);
    assert(display.dataBytes - previousBytes == desired.size());

    desired.fill(0xa0);
    const auto previousCommands = display.commands;
    transfer.queue();
    drain(transfer, display, desired, 12);
    assert(display.commands - previousCommands == 1);
}
