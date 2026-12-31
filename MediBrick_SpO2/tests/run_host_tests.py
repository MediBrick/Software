#!/usr/bin/env python3
"""Check the AFE44XX parser, profile validation, and bounded output without hardware."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

firmware = Path(__file__).resolve().parents[1] / "AFE44XX_Firmware"
source = (firmware / "AFE44XX_Firmware.ino").read_text()
ringbuffer = Path(os.environ.get(
    "AFE_RINGBUFFER_INCLUDE", Path.home() / "Arduino/libraries/UUtzinger_RingBuffer"))
assert (ringbuffer / "RingBuffer.h").is_file(), "Set AFE_RINGBUFFER_INCLUDE to the RingBuffer library directory"


def section(start, end):
    offset = source.index(start)
    return source[offset:source.index(end, offset)]


with tempfile.TemporaryDirectory(prefix="afe44xx-test-") as directory:
    build = Path(directory)
    (build / "Arduino.h").write_text("""
#pragma once
#include <cstddef>
#include <cstdint>
using portMUX_TYPE = int;
constexpr int portMUX_INITIALIZER_UNLOCKED = 0;
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
class Print {
public:
    virtual ~Print() = default;
    virtual size_t write(uint8_t byte) = 0;
    void print(const char* text) {
        while (*text) write(static_cast<uint8_t>(*text++));
    }
    virtual size_t write(const uint8_t* bytes, size_t count) {
        for (size_t i = 0; i < count; ++i) if (!write(bytes[i])) return i;
        return count;
    }
};
""")
    (build / "checks.cpp").write_text(r"""
#include <algorithm>
#include <cassert>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <string>
#include <vector>
#include "AfeProtocol.h"

AfeReply reply;
void replyLine(const char* text) {
    reply.print(text);
    reply.write('\n');
}
""" + section("constexpr char FIRMWARE_VERSION", "constexpr unsigned long BAUDRATE") +
        section("constexpr float kMinTimingFactor", "#if defined(ARDUINO_ADAFRUIT") +
        section("constexpr int8_t BLE_PWR_AUTO", "constexpr float kMinTimingFactor") +
        section("const uint16_t AFE_PREF_SCHEMA_VERSION", "const char     AFE_PREF_NAMESPACE") +
        section("const size_t BLE_NAME_MAX", "char         ble_name") +
        section("struct AfeSettings {", "AfeProfile factoryProfile;") +
        section("bool validProfile(", "void useProfile(") +
        section("bool parseInt(", "bool startsWith(") +
        section("HardwareOptionResult setHardwareOption(", "bool handleOptical(") +
        r"""
constexpr uint8_t CONTROL2 = 0x23, LEDCNTRL = 0x22;
uint32_t control2 = 0, ledControl = 0;
uint8_t afe44xx_txRefVoltage = 0, afe44xx_range = 0;
uint8_t afe44xx_led1Power = 24, afe44xx_led2Power = 24;
bool ignoreLedWrite = false;

uint32_t readAfeRegister(uint8_t address) {
    return address == CONTROL2 ? control2 : ledControl;
}

void afeRegisterTransfer(uint8_t address, uint32_t value) {
    if (address == CONTROL2) control2 = value;
    else if (!ignoreLedWrite) ledControl = value;
}
""" + section("bool configureLedDrive()", "// Check driver-returning setters") +
        section("void helpMenu()", "float nominalDrdyRate()") + r"""
std::vector<AfeBeatResult> replay(uint32_t period, uint32_t samplePeriod, bool flatRed = false) {
    AfePulse pulse;
    std::vector<AfeBeatResult> beats;
    constexpr double tau = 6.283185307179586;
    constexpr uint32_t firstStamp = UINT32_MAX - 400000;
    for (uint32_t elapsed = 0; elapsed < 9000000; elapsed += samplePeriod) {
        const double phase = tau * elapsed / period;
        const double drift = 900.0 * std::sin(tau * elapsed / 16000000.0);
        const double redDelay = tau * 12000.0 / period;
        const int ir = std::lround(300000 - 8000 * std::cos(phase) + drift);
        const int red = std::lround(200000 - (flatRed ? 0 : 2400 * std::cos(phase - redDelay)) + drift);
        if (pulse.update(firstStamp + elapsed, ir, red, samplePeriod, false)) beats.push_back(*pulse.latest());
    }
    return beats;
}

void checkPulse() {
    for (const auto period : {200000u, 800000u, 2000000u}) {
        const auto beats = replay(period, 2000);
        assert(beats.size() >= 9000000 / period - 2);
        for (const auto& beat : beats) {
            assert(std::abs(int(beat.intervalUs) - int(period)) <= 10000);
            assert(beat.irRatio > 0.044f && beat.irRatio < 0.058f);
            assert(beat.redRatio > 0.019f && beat.redRatio < 0.027f);
        }
    }
    assert(replay(800000, 16000).size() >= 9);
    assert(replay(800000, 2000, true).empty());
    assert(replay(160000, 2000).empty());

    AfePulse pulse;
    const auto feed = [&](uint32_t start, uint32_t end, bool clip) {
        unsigned beats = 0;
        for (uint32_t time = start; time < end; time += 2000) {
            const double phase = 6.283185307179586 * time / 800000;
            const float pp = -std::cos(phase) - 0.2f * std::cos(2 * phase);
            const bool accepted = pulse.update(time, 300000 + 10000 * pp, 200000 + 2500 * pp, 2000, clip);
            if (accepted) {
                assert(pulse.latest()->intervalUs == 800000);
                ++beats;
            }
        }
        return beats;
    };
    assert(feed(0, 3100000, false) == 2);
    assert(pulse.latest());
    assert(feed(3200000, 3800000, false) == 0 && !pulse.latest()); // Gap invalidates history.
    assert(feed(3800000, 5900000, false) >= 1);
    assert(feed(5900000, 5902000, true) == 0 && !pulse.latest()); // Clipping invalidates history.
    assert(feed(5902000, 6700000, false) == 0);
    pulse.reset();
    assert(!pulse.latest());
}

int main() {
    checkPulse();
    long integer = 0;
    assert(parseInt("-1", -1, 4, integer) && integer == -1);
    assert(!parseInt("1.0", 0, 2, integer));
    assert(!parseInt("1junk", 0, 2, integer));
    assert(!parseInt("999999999999999999999999", 0, 255, integer));
    float factor = 0;
    assert(parseTiming("0.1", factor) && parseTiming("8", factor));
    for (auto bad : {"", "9", "100", "NaN", "Inf", "1.0tail"}) assert(!parseTiming(bad, factor));

    AfeProfile profile{};
    strcpy(profile.name, "optical bench");
    profile.afe.factor = 1;
    profile.afe.numAverage = 4;
    assert(validProfile(profile));
    profile.mode = 2;
    assert(validProfile(profile));
    profile.mode = 3;
    assert(validProfile(profile));
    profile.mode = 4;
    assert(!validProfile(profile));
    profile.mode = 1;
    profile.afe.powerAFE = 2;
    assert(!validProfile(profile));
    profile.afe.powerAFE = 1;
    profile.usbDecimation = 0;
    assert(!validProfile(profile));
    profile.usbDecimation = 1;
    profile.afe.factor = 100;
    assert(!validProfile(profile));

    AfeSettings settings{};
    for (const auto& entry : kHardwareOptions) {
        const char on[] = {entry.on, 0};
        const char off[] = {entry.off, 0};
        assert(setHardwareOption(on, settings) == HardwareOptionResult::Changed);
        assert(settings.*entry.field == 1);
        assert(setHardwareOption(on, settings) == HardwareOptionResult::Unchanged);
        assert(setHardwareOption(off, settings) == HardwareOptionResult::Changed);
        assert(settings.*entry.field == 0);
        assert(setHardwareOption(off, settings) == HardwareOptionResult::Unchanged);
    }
    for (auto bad : {"", "1", "7", "Z", "G0", "rR"})
        assert(setHardwareOption(bad, settings) == HardwareOptionResult::Invalid);

    control2 = 0x40801;
    assert(configureLedDrive());
    assert(control2 == 0x801 && ledControl == 0x1818);
    afe44xx_txRefVoltage = 2;
    afe44xx_range = 1;
    afe44xx_led1Power = 43;
    afe44xx_led2Power = 67;
    assert(configureLedDrive());
    assert(control2 == 0x60801 && ledControl == 0x12b43);
    ignoreLedWrite = true;
    afe44xx_led1Power = 24;
    assert(!configureLedDrive());

    assert(!opticalHeader(0));
    assert(std::string(opticalHeader(1)) == "time_us,ir_counts,red_counts,ir_ambient_counts,red_ambient_counts,ir_raw_counts,red_raw_counts");
    assert(std::string(opticalHeader(2)) == "time_us,ir_counts,red_counts,ac_dc_ir,ac_dc_red");
    assert(std::string(opticalHeader(3)) == "time_us,ir_counts,red_counts,ac_dc_ir,ac_dc_red,beat_interval_us");
    const AfeBeatResult beat{0.125f, 0.0625f, 750000};
    char row[112];
    const auto format = [&](uint8_t mode, const AfeBeatResult* fields) {
        const auto size = formatOpticalRow(row, sizeof row, mode, 110, 220, 330, 90, 80, 310, 410, fields);
        return std::string(row, size);
    };
    assert(format(1, nullptr) == "110,220,330,90,80,310,410\r\n");
    assert(format(2, nullptr) == "110,220,330\r\n");
    assert(format(3, nullptr) == "110,220,330\r\n");
    assert(format(2, &beat) == "110,220,330,0.12500000,0.06250000\r\n");
    assert(format(3, &beat) == "110,220,330,0.12500000,0.06250000,750000\r\n");
    AfeOutput queue;
    helpMenu();
    assert(reply.enqueue(queue));
    char menu[5888];
    const auto menuSize = queue.pop(menu, sizeof menu);
    const std::string rendered(menu, menuSize);
    assert(rendered.find(FIRMWARE_VERSION) != std::string::npos);
    assert(rendered.find("Save settings with Ps to restore them at boot.") != std::string::npos);
    assert(rendered.find("m2: optical with AC/DC ratios") != std::string::npos);
    assert(rendered.find("m3: m2 with IR trough interval") != std::string::npos);
    for (auto missing : {"Lsu", "Lbu", "Ls<baud>", "Xt1", "Aa reapply"})
        assert(rendered.find(missing) == std::string::npos);
    for (size_t start = 0; start < rendered.size();) {
        const auto end = rendered.find("\r\n", start);
        assert(end != std::string::npos);
        const auto columns = std::count_if(rendered.begin() + start, rendered.begin() + end,
            [](unsigned char byte) { return (byte & 0xc0) != 0x80; });
        assert(columns == 87);
        assert(rendered.compare(start, 4, "[#] ") == 0);
        assert(rendered[start + 4] == '=' || rendered[end - 1] == '|');
        start = end + 2;
    }
    reply.reset();
    static_cast<Print&>(reply).write(reinterpret_cast<const uint8_t*>("one\r\ntwo\n"), 9);
    assert(reply.enqueue(queue));
    char output[32]{};
    const size_t count = queue.pop(output, sizeof output);
    assert(std::string(output, count) == "[#] one\r\n[#] two\r\n");

    reply.reset();
    for (size_t i = 0; i < 6000; ++i) reply.write('x');
    assert(!reply.enqueue(queue) && queue.available() == 0);
    reply.reset();
    reply.write('z');
    char full[8190]{};
    assert(queue.push(full, sizeof full) == sizeof full);
    assert(!reply.enqueue(queue) && queue.available() == sizeof full);
    queue.clear();

    AfeDiagnostics diagnostics;
    diagnostics.write(reinterpret_cast<const uint8_t*>("note\n"), 5);
    diagnostics.drain(queue);
    const size_t diagnostic = queue.pop(output, sizeof output);
    assert(std::string(output, diagnostic) == "[#] note\r\n");
}
""")
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    binary = build / "checks"
    subprocess.run([*compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    f"-I{build}", f"-I{firmware}", f"-I{ringbuffer}",
                    str(build / "checks.cpp"), str(firmware / "AfePulse.cpp"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
    print("AFE44XX parser, profiles, hardware options, LED drive, pulse detector, and CSV framing passed")
