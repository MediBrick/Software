# Activity Brick v2 development tasks

The hardware has yet to arrive. Firmware development can continue with Feather ESP32-S3 builds and simulated inputs. Flashing, calibration, and measurements are pending hardware.

- [x] Review [Specifications.md](Specifications.md) and record the pin map, initial bring-up rates, and interrupt plan for the first build.
- [x] Set up the [shared Activity v2 board configuration](ActivityBrickV2Board.h) for the hardware-test sketches and firmware. Use it in the BMP581 and MAX-M10S sketches, select MAX-M10S for the current assembly, and leave optional PPS and BMI323 INT2 disabled by default.

## BMI323

- [x] Create [uutzinger/UUtzinger_BMI323](https://github.com/uutzinger/UUtzinger_BMI323) and clone it to `~/Documents/GitHub/UUtzinger_BMI323`.
- [x] Import the BMI323 files from [Bosch BMI3XY SensorAPI v2.4.0](https://github.com/boschsensortec/BMI3XY_SensorAPI/tree/b3033e78bc6e2c2e473f24e6d79afef0e16c4655) with the BSD-3-Clause license. Verify the vendored files against the original.
- [x] Implement Arduino I²C initialization, reset, configuration readback, paired accel/gyro reads, and gyro data-ready on INT1. Verify paired readiness, scaling, zero gyro, short reads, and reset recovery with a mock bus.
- [x] Compile the library polling example and the [MediBrick BMI323 test sketch](MediBrick_Activity_BMI323_Test/MediBrick_Activity_BMI323_Test.ino) for Feather ESP32-S3. The test sketch timestamps samples in polling and interrupt modes.
- [ ] Flash the BMI323 test sketch. Verify approximately 1 g in six orientations, gyro response and sign on each axis, near-zero gyro at rest, and 100 Hz sample and D5 interrupt timing.
- [ ] Decide whether firmware needs FIFO after measuring sample timing. If selected, implement it and run the FIFO checks before enabling it in firmware.

## BMM350

- [x] Create [uutzinger/UUtzinger_BMM350](https://github.com/uutzinger/UUtzinger_BMM350) and clone it to `~/Documents/GitHub/UUtzinger_BMM350`.
- [x] Import Bosch BMM350 SensorAPI [v1.10.0](https://github.com/boschsensortec/BMM350_SensorAPI/tree/3daf377ccaf589319c0d41af192105e9275987a2) with its BSD-3-Clause license. Verify the imported files against the original and compile the default floating-point source for ESP32-S3.
- [x] Implement the Arduino I²C wrapper with Bosch initialization/reset, sample configuration, compensated XYZ and temperature readings, and latched data-ready support. Verify reset, stale data, and incomplete I²C transfers with a mock bus. Use the default floating-point mode. The optional fixed-point out-of-range checks in v1.10.0 pass 64-bit values to `abs(int)` and need review before use.
- [x] Compile the library polling example and the [MediBrick BMM350 test sketch](MediBrick_Activity_BMM350_Test/MediBrick_Activity_BMM350_Test.ino) for Feather ESP32-S3.
- [ ] Flash the BMM350 test sketch. Verify axis response and D6 interrupts, and capture installed-board calibration and interference data.

## BMP581

- [x] Clone the existing [uutzinger/Arduino_BMP581](https://github.com/uutzinger/Arduino_BMP581) fork to `~/Documents/GitHub/Arduino_BMP581` and connect the SparkFun `upstream` remote. The upstream base is `073ce 7c3ddc197f4a8ae406bd1150ff5d61a6af1`. The fork already has two commits that update the Bosch core and SPI handling.
- [x] Patch short-read handling and preserve the existing API. Verify full, empty, and partial transfers and recovery with a mocked I²C bus. Compile the basic I²C example for Feather ESP32-S3.
- [x] Add and compile the [MediBrick BMP581 test sketch](MediBrick_Activity_BMP581_Test/MediBrick_Activity_BMP581_Test.ino) for Feather ESP32-S3 with polling and data-ready interrupt modes.
- [ ] Flash the BMP581 sketch and verify steady readings, elevation response, effective configuration, and D9 interrupts on the board. Exercise the selected FIFO burst size if firmware will use FIFO.

## MAX-M10S

- [x] Keep SparkFun GNSS v3 and define the MAX-M10S UART and power settings in the [shared board configuration](ActivityBrickV2Board.h).
- [x] Add and compile the [MediBrick MAX-M10S test sketch](MediBrick_Activity_MAX_M10S_Test/MediBrick_Activity_MAX_M10S_Test.ino) for Feather ESP32-S3.
- [ ] Flash the MAX-M10S test sketch and record UART detection, outdoor fix, PPS where wired, and power-cycle results.

## ZED-F9P (optional assembly)

- [x] Keep SparkFun GNSS v3 and reserve UART1, UART2, power control, and `RTK_STAT` pins in the [shared board configuration](ActivityBrickV2Board.h).
- [ ] Add and compile a ZED-F9P test sketch that uses the reserved pins for UART1, UART2 corrections, power control, and `RTK_STAT`.
- [ ] When the ZED-F9P assembly is available, flash the test sketch. Verify a standalone fix before feeding RTCM, then record RTK status and correction-loss behavior.

## UUtzinger_Fusion

- [x] Review [x-io Fusion](https://github.com/xioTechnologies/Fusion) and [pyIMU 1.0.5](https://github.com/uutzinger/pyIMU/tree/6e6b0da4ae2d96ade6a909fe6122cf6881445412), including local generated C changes. Use x-io for AHRS and port the pyIMU Motion methods and corrected body-to-Earth regression.
- [x] Create the local `UUtzinger_Fusion` repository. Import x-io Fusion 1.3.4 with its license, add Arduino metadata, and compile the example for Feather ESP32-S3.
- [x] Implement and document NED axes, input units, sample and magnetic timing, and allocation-free updates. Run host checks for known poses, body and Earth acceleration, motion, timestamps, and magnetic rejection.
- [x] Add pyIMU-style inertial and magnetic calibration helpers and a sensor-to-body axis map. Verify the formulas and rotation signs on the host and document the synthetic alignment example.
- [x] Create [uutzinger/UUtzinger_Fusion](https://github.com/uutzinger/UUtzinger_Fusion) and publish the initial library commit `d49f72e` on `main`.
- [ ] Run the synthetic example on Feather ESP32-S3 and record update time and runtime memory. Repeat with calibrated sensor input after board alignment. Rerun the reference checks after any optimization.

## Installers

- [x] Switch both root installers to the patched BMP581 fork. Verify that clean SparkFun checkouts can fast-forward in place and compile the Activity v1 and v2 BMP581 sketches against the migrated library.
- [x] Publish the Arduino BMI323 (`59f1edb`) and BMM350 (`095e165`) drivers on GitHub and switch both root installers to them. Verify both installs and an up-to-date rerun in a temporary Arduino sketchbook with Bash.
- [x] Add `UUtzinger_Fusion` to both root installers. Verify a clean Bash install from GitHub and an up-to-date rerun.

## Activity_Firmware

### Implementation and offline checks

- [x] Create the [Activity firmware scaffold](Activity_Firmware/Activity_Firmware.ino) using the Stethoscope firmware's setup, loop, and USB command conventions. Compile for the Feather ESP32-S3.
- [x] Add and compile the [Activity v2 Fusion test sketch](MediBrick_Activity_Fusion_Test/MediBrick_Activity_Fusion_Test.ino) for Feather ESP32-S3. Verify timestamp handling and a known yaw turn with simulated interrupt-driven samples.
- [x] Integrate `UUtzinger_Fusion` with timestamped BMI323 and BMM350 samples. Transfer interrupt acquisition, calibration, and axis mapping from the bench sketch to [Activity_Firmware](Activity_Firmware/Activity_Firmware.ino). Compile both for Feather ESP32-S3 and verify simulated timing, calibration, and a known yaw turn.
- [x] Add timestamped BMI323, BMM350, and Fusion output over USB. Use the ring buffer to queue complete CSV rows. Verify short writes and drop reporting with simulated USB backpressure.
- [x] Add BMI323 and BMM350 engineering commands, versioned ESP32 flash settings, and a Stethoscope-style help menu. Check validation, rollback, save/load/clear, and startup recovery with simulated drivers and storage.
- [x] Integrate BMP581 pressure and temperature at 25 Hz on the shared I²C bus with D9 data-ready. Add absolute and zeroed pressure and altitude to USB output. Verify conversions, sample freshness, and failure isolation with simulated inputs.
- [x] Integrate MAX-M10S UART1, 1 Hz NAV-PVT output, and explicit power control with GNSS off at boot. Verify power sequencing, retries, and fix validity with simulated UART and NAV-PVT data.
- [x] Integrate Nordic UART BLE commands and telemetry using the Stethoscope link, radio, and flash settings. Verify independent USB/BLE output, restart behavior, and migration of older settings with simulated clients.
- [x] Implement D12 hold-and-release deep sleep and wake. Wait for GNSS UART and switched-rail shutdown, stop BLE, and hold D10 low in sleep. Verify button timing and shutdown sequencing with simulated inputs.
- [x] Analyze which Activity code should move out of the sketch and compare co-located source files with a `src/` directory. See the [source layout decision](Activity_Firmware/Firmware_Comparison.md#source-layout-decision).
- [x] Compare Activity, Stethoscope, and MAX30001G firmware for boot visibility, command handling, logging, telemetry, and driver reporting. See the [firmware comparison](Activity_Firmware/Firmware_Comparison.md).
- [x] Review the proposed changes from Firmware_Comparison.md and Codex analysis summary and select the first implementation task as shown below.
- [x] Add the USB Serial startup trigger and prompt. Press Enter to continue or let startup resume after five seconds.
- [x] Move [I²C sensor acquisition](Activity_Firmware/SensorAcquisition.cpp) and the [GNSS worker](Activity_Firmware/GnssReceiver.cpp) into separate header and source pairs. Compile Activity and all five bench sketches for the Feather ESP32-S3 and recheck GNSS shutdown and NVS migration in host simulations.
- [x] Standardize Activity USB and BLE command input on BLESerial 2.0.1 `Linereader.h` and update both installer pins. Verify framing, reply rOneDrive_Mirrors/test_folderouting, and BLE peer changes in host simulations and compile for the Feather ESP32-S3.
- [x] Add [Activity diagnostics](Activity_Firmware/Activity_Firmware.md#diagnostics) with immediate startup, a retained boot report, rate-limited I²C warnings and recovery messages, and per-sensor last errors in `i`. Compile for Feather ESP32-S3 and verify late USB, setup fallback, fault repetition, and recovery in host simulations.
- [x] Adopt the common [mode and start/stop commands](Activity_Firmware/Activity_Firmware.md#measurement-modes). Preserve command aliases, document Activity's `R` in Hz and Stethoscope's in kHz, and require an explicit GNSS power-on after boot. Verify mode transitions, USB/BLE control, persistence migration, and GNSS boot policy in host simulations.
- [x] Use `LOGI`, `LOGW`, and `LOGE` for [Activity diagnostics](Activity_Firmware/Activity_Firmware.md#diagnostics). Queue firmware and BLE library logs on USB, preserve command replies on the issuing link at `l5`, and verify routing and backpressure in host simulations.
- [x] Record [transport backpressure findings](Activity_Firmware/Firmware_Comparison.md#transport-backpressure) and add implementation tasks for [MAX30001G](../../MediBrick_ECG_BIOZ/MAX30001G_Firmware/TODOList.md) and [Stethoscope](../../MediBrick_Stethoscope/Stethoscope_Firmware/TODOList.md).
- [x] Implement `Ls<baud>` for the host UART and `Li`/`LI` for 100/400 kHz I²C. Save both with `Ps` and verify migration from older settings records.
- [x] Add the [OLED status and battery screens](Activity_Firmware/Activity_Firmware.md#display-battery-and-sleep), MAX17048 monitoring, GNSS fix and sensor fault indicators, and D12 screen switching and sleep. Verify optional-device handling and sleep sequencing in host simulations.

### Hardware bring-up and validation

- [ ] Run the BMI323, BMM350, BMP581, and MAX-M10S hardware tests. Flash the Fusion test sketch and check D5/D6 timing, orientation signs, near-zero gravity-removed acceleration at rest, and magnetic disturbance and recovery.
- [ ] Verify timestamped sensor and Fusion output over USB with the assembled board. Open USB after startup and confirm `i` still shows the boot report alongside live sensor health. Confirm orientation and magnetic disturbance handling, then verify GNSS and BLE.
- [ ] Change BMI323 and BMM350 settings over USB on the assembled board. Verify the effective settings, save and power-cycle to check flash restore, then clear the saved profile and confirm defaults at the next boot.
- [ ] Verify BMP581 pressure and altitude on the assembled board. Zero both at the starting height, raise and lower the brick, and confirm the expected pressure and altitude signs before returning to absolute mode.
- [ ] With the GNSS antenna fitted, verify the D10 switched rail starts off, `G1` acquires an outdoor fix, and `G0` and reboot shut down UART and the receiver. Compare NAV-PVT rate, timestamps, and USB fix fields.
- [ ] Connect from SerialUI over BLE. Verify command replies and telemetry with USB connected, reconnect after a radio mode change, and check that a saved BLE name, mode, and power survive reboot.
- [ ] On the assembled board, verify `m0`–`m4`, `.`, `>`, `<`, and saved `A0`/`A1`. Confirm that `z` controls telemetry independently and D10 stays low at boot with saved `m3` or `m4`.
- [ ] Verify that D12 sleeps only after release and wakes on the next press. Measure D10, the main GNSS rail, and battery current in deep sleep. Check the current contribution from the unswitched `V_BACKUP` rail and confirm that the main rail stays off after wake until `G1`.
- [ ] Verify both OLED screens and compare gauge voltage with a meter. Check that a tap switches screens, a hold shows the release prompt, and the OLED goes dark in sleep. Verify the GNSS `FIX` indicator outdoors and check a missing or faulted I²C sensor.
- [ ] Record final results for sensor-only and MAX-M10S operation. Record RTK correction results when a ZED-F9P assembly is available.

#### Acquisition timing and I²C follow-up

Use the [firmware comparison](Activity_Firmware/Firmware_Comparison.md) to guide the I²C investigation.

- [ ] Capture the baseline after startup at 100 kHz I²C in `m2`. Use BMI323 at 100 Hz and BMM350/BMP581 at 25 Hz. Run each condition for 60 seconds with telemetry off, USB only, BLE only, and both. Repeat in `m4` with the GNSS antenna fitted and NAV-PVT arriving. Record the mode, rates, and telemetry decimation for every run.
- [ ] Take `i` before and after each run. Record per-sensor interrupt, accepted-sample, miss, and read-error deltas, along with observed rates, sample age, maximum acquisition service time, Fusion timing gaps, and per-link telemetry drops. The maximum service time is cumulative since boot. Use a fresh boot for each condition when comparing those maxima. Check for periods near 10 ms on BMI323 and 40 ms on BMM350/BMP581. If the counters leave the cause unclear, capture SDA/SCL and D5/D6/D9 with a logic analyzer or temporary timing instrumentation to measure the longest I²C transactions and data-ready-to-read latency.
- [ ] Repeat the intended operating profile with the OLED connected. Switch pages during streaming and record maximum panel service time, acquisition misses, and sensor read errors. Compare those measurements with the OLED disconnected.
- [ ] Decide whether the current I²C implementation meets the expected sample rates and leaves margin before the next data-ready event under the intended load. Investigate recurring sensor misses, read errors, or Fusion gaps. If only transport drops increase, adjust telemetry decimation or link settings. If acquisition misses deadlines, use the captures to choose a change. To test the clock on verified wiring, compare `Li` at 100 kHz against `LI` at 400 kHz with the sample rates held fixed. Other options include a shorter transaction timeout, bounded retries, or BMI323 FIFO batching.
- [ ] If an I²C change is needed, change one factor at a time and repeat the baseline and intended operating profiles. Compare rates, deadline margin, misses, and errors before choosing the production settings.
