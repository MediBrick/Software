#!/usr/bin/env python3
"""Build and run the Spirometer firmware's hardware-free checks."""

import argparse
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

TESTS = Path(__file__).resolve().parent
FIRMWARE = TESTS.parent / "Spirometer_Firmware"
SKETCH = (FIRMWARE / "Spirometer_Firmware.ino").read_text()


def section(start, end, source=SKETCH):
    offset = source.index(start)
    return source[offset:source.index(end, offset)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--development-profiles", action="store_true",
                        help="Also read older NVS records used during development.")
    args = parser.parse_args()
    constants = section("constexpr uint32_t kDefaultSerialBaud", "// ================ Saved profile")
    profile = section("struct LinkSettings", "// =========== Active settings")
    with tempfile.TemporaryDirectory(prefix="spirometer-host-") as directory:
        build = Path(directory)
        excerpts = {
            "constants.inc": constants,
            "profile.inc": profile,
            "storage.inc": section("bool printableBleName(", "// ====================== Firmware version"),
            "help.inc": section("constexpr char kFirmwareVersion", "// ============= USB and BLE queues")
                        + section("void printHelp(", "const char *bleState()"),
            "headers.inc": section("bool telemetryIncludesVolume() {", "bool usbDataEnabled()"),
            "telemetry.inc": section("void serviceStatusLink(", "// =================== Command input"),
            "panel_timing.inc": section("struct SpirometerPanelTiming", "// Operates on the shared Wire bus",
                                        (FIRMWARE / "SpirometerPanel.h").read_text()),
            "panel_service.inc": section("void SpirometerPanel::service(", "bool SpirometerPanel::setDisplayPower(",
                                         (FIRMWARE / "SpirometerPanel.cpp").read_text()),
            "bus_state.inc": section("bool busReady = false;", "uint32_t lastStatusMs"),
            "clock_state.inc": section("struct ClockSetupFailure", "bool busReady = false;"),
            "acquisition.inc": section("bool configureBus(", "// ==================== Applying a profile"),
            "profile_apply.inc": section("bool applyProfileClock(", "void applyProfile(Settings"),
            "modes.inc": section("const char *measurementModeName(", "const char *volumeStateName("),
            "parse.inc": section("bool parseInteger(", "// --- Profile commands"),
            "controls.inc": section("void printAcquisitionStatus(Print &output) {", "// --- OLED power and contrast"),
            "volume_status.inc": section("void printVolumeStatus(Print &output) {", "void printSettings("),
            "pressure_command.inc": section("void handlePressureCommand(", "// --- Acquisition and measurement"),
            "link_command.inc": section("void handleLinkCommand(", "// --- Telemetry reporting commands"),
            "profile_command.inc": section("void handlePersistenceCommand(", "// --- USB, BLE, and I2C link commands"),
            "boot.inc": section("void restorePeripheralPins(", "void requestSleep()")
                        + section("void sampleBatteryBeforeAcquisition(", "// ===== Main loop"),
            "ble_state.inc": section("bool bleOn = false;", "// =============== CSV telemetry"),
            "ble.inc": section("bool bleSessionReady()", "bool bleDataEnabled()")
                       + section("void noteBleSessionChange(", "void startBle(")
                       + section("void discardBleInput(", "// Apply radio and logging changes"),
            "usb.inc": section("void resetUsbSession()", "// Hand off only the bytes USB"),
            "reply_append.inc": section("size_t append(const uint8_t *data", "    char buffer[kReplyBytes]"),
        }
        for filename, source in excerpts.items():
            (build / filename).write_text(source)

        cases = [
            ("measurement", [], ["SpirometerBatteryPolicy.cpp", "SpirometerFlow.cpp", "SpirometerPressure.cpp", "SpirometerVolume.cpp"]),
            ("storage", [], []),
            ("panel_transfer", [], []),
            ("control", [], ["SpirometerBatteryPolicy.cpp", "SpirometerVolume.cpp"]),
            ("transport", [], []),
            ("transport", ["-DARDUINO_USB_MODE=1"], []),
        ]
        compiler = shlex.split(os.environ.get("CXX", "g++"))
        for name, options, sources in cases:
            binary = build / name
            subprocess.run([
                *compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
                f"-I{build}", f"-I{TESTS / 'fakes'}", f"-I{FIRMWARE}",
                *options,
                str(TESTS / f"{name}_test.cpp"),
                *(str(FIRMWARE / source) for source in sources), "-o", str(binary),
            ], check=True)
            command = [str(binary)]
            if name == "storage" and args.development_profiles:
                command.append("--development-profiles")
            subprocess.run(command, check=True)
            print(f"{name}{' (Hardware CDC)' if options else ''}: passed", flush=True)


if __name__ == "__main__":
    main()
