# Activity Brick v2 development tasks

Activity v2 hardware is on the bench. The operator reports that the BMI323, BMM350, and BMP581 test sketches ran. The detailed axis, timing, and calibration checks below still need recorded results. The MAX-M10S antenna is not yet available.

- [x] Review [Specifications.md](Specifications.md) and record the pin map, initial bring-up rates, and interrupt plan for the first build.
- [x] Set up the [shared Activity v2 board configuration](ActivityBrickV2Board.h) for the hardware-test sketches and firmware. Use it in the BMP581 and MAX-M10S sketches, select MAX-M10S for the current assembly, and leave optional PPS and BMI323 INT2 disabled by default.

## BMI323

- [x] Create [uutzinger/UUtzinger_BMI323](https://github.com/uutzinger/UUtzinger_BMI323) and clone it to `~/Documents/GitHub/UUtzinger_BMI323`.
- [x] Import the BMI323 files from [Bosch BMI3XY SensorAPI v2.4.0](https://github.com/boschsensortec/BMI3XY_SensorAPI/tree/b3033e78bc6e2c2e473f24e6d79afef0e16c4655) with the BSD-3-Clause license. Verify the vendored files against the original.
- [x] Implement Arduino I²C initialization, reset, configuration readback, paired accel/gyro reads, and gyro data-ready on INT1. Verify paired readiness, scaling, zero gyro, short reads, and reset recovery with a mock bus.
- [x] Compile the library polling example and the [MediBrick BMI323 test sketch](MediBrick_Activity_BMI323_Test/MediBrick_Activity_BMI323_Test.ino) for Feather ESP32-S3. The test sketch timestamps samples in polling and interrupt modes.
- [x] Verify stationary polling on hardware at 100 kHz. The reported rate was 99.9 Hz with 8,078 samples, zero missed pairs, and zero errors. In the ten supplied stationary rows, mean acceleration was `(-0.017, -0.021, +1.006) g` and mean gyro was `(-0.273, -0.070, -0.066) °/s`.
- [x] Verify D5 interrupt mode on hardware. The supplied log showed 99.0 Hz and 1,126 additional edges for 1,126 additional samples, with zero missed pairs and zero read errors. Muting streaming still allowed an on-demand status report.
- [x] Complete the six-orientation acceleration check and verify gyro response and sign on each axis. Both behaved as expected on the bench.
- [ ] Decide whether firmware needs FIFO after measuring sample timing. If selected, implement it and run the FIFO checks before enabling it in firmware.

## BMM350

- [x] Create [uutzinger/UUtzinger_BMM350](https://github.com/uutzinger/UUtzinger_BMM350) and clone it to `~/Documents/GitHub/UUtzinger_BMM350`.
- [x] Import Bosch BMM350 SensorAPI [v1.10.0](https://github.com/boschsensortec/BMM350_SensorAPI/tree/3daf377ccaf589319c0d41af192105e9275987a2) with its BSD-3-Clause license. Verify the imported files against the original and compile the default floating-point source for ESP32-S3.
- [x] Implement the Arduino I²C wrapper with Bosch initialization/reset, sample configuration, compensated XYZ and temperature readings, and latched data-ready support. Verify reset, stale data, and incomplete I²C transfers with a mock bus. Use the default floating-point mode. The optional fixed-point out-of-range checks in v1.10.0 pass 64-bit values to `abs(int)` and need review before use.
- [x] Compile the library polling example and the [MediBrick BMM350 test sketch](MediBrick_Activity_BMM350_Test/MediBrick_Activity_BMM350_Test.ino) for Feather ESP32-S3.
- [x] Verify D6 interrupt sampling on hardware. The supplied log showed 25.0 Hz and 72 additional edges for 72 additional samples, with zero coalesced edges and zero read errors. The stationary field magnitude was 50.77–51.78 µT. The on-demand status report worked with streaming muted.
- [x] Verify axis response during rotation. On the bench, the axis readings changed during rotation and returned to their starting values when the brick returned to its starting orientation.
- [ ] Capture installed-board calibration and interference data.

## BMP581

- [x] Clone the existing [uutzinger/Arduino_BMP581](https://github.com/uutzinger/Arduino_BMP581) fork to `~/Documents/GitHub/Arduino_BMP581` and connect the SparkFun `upstream` remote. The upstream base is `073ce 7c3ddc197f4a8ae406bd1150ff5d61a6af1`. The fork already has two commits that update the Bosch core and SPI handling.
- [x] Patch short-read handling and preserve the existing API. Verify full, empty, and partial transfers and recovery with a mocked I²C bus. Compile the basic I²C example for Feather ESP32-S3.
- [x] Add and compile the [MediBrick BMP581 test sketch](MediBrick_Activity_BMP581_Test/MediBrick_Activity_BMP581_Test.ino) for Feather ESP32-S3 with polling and data-ready interrupt modes.
- [x] Verify stationary polling on hardware. The eight complete reports showed 25.0 Hz and zero read errors. Pressure ranged from 93,860.00 to 93,860.97 Pa and die temperature from 20.99 to 21.01 °C.
- [x] Verify D9 interrupt sampling on hardware. The supplied log showed 25.0 Hz and 161 additional edges for 161 additional samples, with zero missed edges and zero read errors. The on-demand report worked with streaming muted.
- [ ] Record effective configuration at startup. The standalone elevation check is deferred. Exercise the selected FIFO burst size if firmware will use FIFO.

## Battery and GNSS power bench test

- [x] Add and compile the [GNSS Power and Battery Test](MediBrick_Activity_GNSS_Power_Test/MediBrick_Activity_GNSS_Power_Test.ino).
- [ ] Upload the power test to the Feather ESP32-S3. Connect the LiPo and open USB Serial at 115200 baud. The antenna can stay disconnected. Send `?` to confirm the loaded sketch.
- [ ] Send `i` and save the report. Measure BAT to board GND and compare it with the gauge voltage. Record both readings, estimated state of charge, charge trend, the Feather CHG LED state, and whether the OLED matches the serial values.
  - Bench observation with D10 low: the OLED and MAX17048 were detected with zero I²C errors. The reported battery voltage rose from 4.009 V to 4.012 V. The yellow CHG LED was lit with the battery connected. The meter comparison is still open.
  - Longer observation with GNSS off: battery voltage rose from 4.009 V to 4.044 V to 4.069 V. Estimated state of charge moved from 91.6% to 86.1% to 85.2%, while the estimated rate moved from −30.37 to −12.27 to −0.83 percentage points per hour. The log entries omit elapsed time and battery current.
- [x] Verify manual GNSS rail switching. On the bench, `1` brought C18 pad 1 (`GNSS_3V3`) to 3.29 V and `0` shut the rail off. `V_BACKUP` measured about 3 V.
- [ ] Measure C18 pad 1 to GND at boot before sending a command. Expect near 0 V. [Bench instructions](README.md#battery-and-gnss-power-bench-test)
- [ ] Send `z` to stop periodic serial reports. Wait longer than five seconds and confirm the OLED still updates and `i` still returns a report. Send `z` again and confirm periodic reports resume.

## MAX-M10S

- [x] Keep SparkFun GNSS v3 and define the MAX-M10S UART and power settings in the [shared board configuration](ActivityBrickV2Board.h).
- [x] Add and compile the [MediBrick MAX-M10S test sketch](MediBrick_Activity_MAX_M10S_Test/MediBrick_Activity_MAX_M10S_Test.ino) for Feather ESP32-S3.
- [x] Verify MAX-M10S UART communication. The bench log identified MAX-M10S firmware SPG 5.10 on UART1 at 9600 baud, with NAV-PVT at 1.00 Hz. With the antenna disconnected, it reported fix type 0 and zero satellites used. After `z` paused streaming, `s` reported a fresh NAV-PVT message with an age of 703 ms. A second `z` resumed reports at 1.00 Hz.
- [ ] Verify the MAX-M10S UART sketch starts with the main rail off. Use `p` to switch it off and back on, then confirm receiver detection and NAV-PVT resume.
- [ ] Fit the antenna and record an outdoor fix and PPS, if wired.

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
- [x] Analyze which Activity code should move out of the sketch and compare co-located source files with a `src/` directory. See the [source layout decision](../../Firmware_Comparison.md#source-layout-decision).
- [x] Compare Activity, Stethoscope, and MAX30001G firmware for boot visibility, command handling, logging, telemetry, and driver reporting. See the [firmware comparison](../../Firmware_Comparison.md).
- [x] Review the proposed changes from [Firmware_Comparison.md](../../Firmware_Comparison.md) and Codex analysis summary and select the first implementation task as shown below.
- [x] Add the USB Serial startup trigger and prompt. Press Enter to continue or let startup resume after five seconds.
- [x] Move [I²C sensor acquisition](Activity_Firmware/SensorAcquisition.cpp) and the [GNSS worker](Activity_Firmware/GnssReceiver.cpp) into separate header and source pairs. Compile Activity and all five bench sketches for the Feather ESP32-S3 and recheck GNSS shutdown and NVS migration in host simulations.
- [x] Standardize Activity USB and BLE command input on BLESerial 2.0.1 `Linereader.h` and update both installer pins. Verify framing, reply routing, and BLE peer changes in host simulations and compile for the Feather ESP32-S3.
- [x] Add [Activity diagnostics](Activity_Firmware/Activity_Firmware.md#diagnostics) with immediate startup, a retained boot report, rate-limited I²C warnings and recovery messages, and per-sensor last errors in `i`. Compile for Feather ESP32-S3 and verify late USB, setup fallback, fault repetition, and recovery in host simulations.
- [x] Adopt the common [mode and start/stop commands](Activity_Firmware/Activity_Firmware.md#measurement-modes). Preserve command aliases, document Activity's `R` in Hz and Stethoscope's in kHz, and require an explicit GNSS power-on after boot. Verify mode transitions, USB/BLE control, persistence migration, and GNSS boot policy in host simulations.
- [x] Use `LOGI`, `LOGW`, and `LOGE` for [Activity diagnostics](Activity_Firmware/Activity_Firmware.md#diagnostics). Queue firmware and BLE library logs on USB, preserve command replies on the issuing link at `l5`, and verify routing and backpressure in host simulations.
- [x] Record [transport backpressure findings](../../Firmware_Comparison.md#transport-backpressure) and add implementation tasks for [MAX30001G](../../MediBrick_ECG_BIOZ/MAX30001G_Firmware/TODOList.md) and [Stethoscope](../../MediBrick_Stethoscope/Stethoscope_Firmware/TODOList.md).
- [x] Implement `Ls<baud>` for the host UART and `Li`/`LI` for 100/400 kHz I²C. Save both with `Ps` and verify migration from older settings records.
- [x] Add the [OLED status and battery screens](Activity_Firmware/Activity_Firmware.md#display-battery-and-sleep), MAX17048 monitoring, GNSS fix and sensor fault indicators, and D12 screen switching and sleep. Verify optional-device handling and sleep sequencing in host simulations.

### Onboard calibration plan

- [x] Add the [two-minute calibration capture](Activity_Firmware/Activity_Firmware.md#calibration-data-capture) with an OLED countdown and a prompt to rotate the assembled brick slowly about all three axes. Record timestamped native-axis BMI323 accelerometer and BMM350 magnetic pairs to bounded RAM, then save to the filesystem and support USB export.
- [x] Guide the [twelve rotation poses](Activity_Firmware/Activity_Firmware.md#guided-two-minute-rotation-sequence) on the OLED and the command link. Keep the first pose still for ten seconds, then prompt turns and holds at five-second intervals.
- [x] Extract [steady accelerometer pose averages](Activity_Firmware/Activity_Firmware.md#accelerometer-pose-selection) for the QR input. Skip turns and settling, reject unstable windows, consolidate duplicate directions, and report approximate axis coverage.
- [x] Add the [magnetometer fit pipeline](Activity_Firmware/Activity_Firmware.md#magnetometer-fitting-pipeline) with equal-weight and robust refit passes, sustained disturbance detection, coverage, and residual diagnostics.
- [x] Fit and report candidate `Fao`, `Fas`, `Fmo`, and `Fmm` coefficients at capture completion using [incremental QR](Activity_Firmware/Activity_Firmware.md#incremental-qr-and-fit-review). Check rank, conditioning, and ellipsoid validity.
- [x] Add a [saved calibration site](Activity_Firmware/Activity_Firmware.md#calibration-site) for WGS‑84 gravity and the WMM2025 magnetic field reference.
- [ ] Verify capture on the assembled brick. Check orientation coverage, timestamp pairing, RAM use, and acquisition misses. Verify filesystem saving, USB export, and retention of a previous capture when a new save fails.
- [ ] Check fit coverage, conditioning, and corrected-magnitude residuals on real captures. Verify manual entry and saving of reviewed candidates. Treat residual magnetic alignment `Fmr` as a separate calibration that needs a reference orientation or synchronized inertial data.
- [ ] Validate with known synthetic offsets and gains, compare the onboard and desktop fits on the same recording, and check the accepted calibration against a separate capture. Measure capture timing and solver RAM use and runtime on the Feather.

### Hardware bring-up and validation

#### Sensor checks and 400 kHz I²C

Use the three individual bench sketches at 115200 baud. They start at 100 kHz in polling mode. Send `i` in each sketch to check its data-ready interrupt. Save the startup/configuration lines and rate/error summaries in both modes.

- [x] **BMI323 first.** The [BMI323 test](MediBrick_Activity_BMI323_Test/MediBrick_Activity_BMI323_Test.ino) passed stationary polling, D5 interrupt sampling, six-face acceleration, and gyro response and sign. See the [BMI323 results](#bmi323).
- [x] **BMM350 next.** The [BMM350 test](MediBrick_Activity_BMM350_Test/MediBrick_Activity_BMM350_Test.ino) passed the axis-response and 25 Hz D6 interrupt checks. See the [BMM350 results](#bmm350).
- [x] **BMP581.** The [BMP581 test](MediBrick_Activity_BMP581_Test/MediBrick_Activity_BMP581_Test.ino) showed steady pressure and temperature at rest and 25 Hz in both polling and D9 interrupt modes. See the [BMP581 results](#bmp581).
- [x] **Shared I²C at 400 kHz with a 2 ms panel timeout.** Verified in [Activity Firmware](Activity_Firmware/Activity_Firmware.ino) in `m2` with the OLED active and USB telemetry, BLE, and GNSS off.
  - **100 kHz baseline passed.** Between uptime 84 s and 205 s in `m2`, BMI323 added 12,007 samples, BMM350 added 3,018, and BMP581 added 3,017. Each added exactly as many data-ready edges as samples. Missed counts stayed at 10/1/0 and read errors at 0/0/0. Fusion skips and timing gaps stayed at zero. Maximum I²C acquisition service time reached 7,387 µs. USB telemetry, BLE, and GNSS were off, and the firmware reported the OLED unavailable.
  - **400 kHz run showed intermittent errors.** The reported rates stayed near 100/25/25 Hz, sensor missed counts stayed at 10/1/0, and Fusion skips and gaps stayed at zero. BMI323 logged one communication error (`-2`) and recovered. Battery gauge errors rose from 1 to 9, and the OLED remained unavailable. The 7,387 µs acquisition maximum includes the earlier 100 kHz run because the counter is cumulative since boot.
  - **Returned to 100 kHz.** The first report after the switch showed 99/25/25 Hz and unchanged BMI323/BMM350 miss counts of 10/1. BMI323 had two cumulative communication errors. This report sets a baseline for later BMI323 and BMM350 comparisons. The excerpt ends before the BMP581 counters and battery and OLED lines.
  - **OLED recovery verified at 100 kHz.** The updated firmware reported one failed OLED probe followed by a successful retry at `0x3C`. From uptime 7 s to 205 s in `m2` at the 2 ms automatic timeout, the OLED stayed ready. BMI323, BMM350, and BMP581 added 19,733/4,961/4,959 samples, matching their edge-count increases. Misses stayed at 11/1/0. Sensor, gauge, and display errors and Fusion skips and gaps stayed at zero. Maximum panel service time was 8,274 µs by the first report and remained unchanged. USB telemetry, BLE, and GNSS were off.
  - **400 kHz with 2 ms passed.** From uptime 337 s to 730 s in the same boot, BMI323, BMM350, and BMP581 added 39,162/9,845/9,840 samples and the same numbers of edges. The 11/1/0 startup misses stayed unchanged. Sensor, gauge, and display read errors and Fusion skips and gaps stayed at zero. The OLED stayed ready with no additional probe failures. The cumulative maximum I²C acquisition and panel service times stayed at 7,513 µs and 8,274 µs respectively.

#### Repeat the I²C clock and timeout comparison after moving the setup

Start a fresh series with the assembled wiring, power connections, and OLED page held fixed. Use Activity Firmware in `m2` with default sensor rates, the OLED ready, and USB telemetry, BLE, and GNSS off. Keep the runs on the same boot. After each command pair, use `i` to confirm the effective clock and timeout. Save a full `i` report before and after six minutes, then compare the changes in sensor misses and read errors, OLED and gauge errors, probe failures, and Fusion skips and gaps.

- [x] `Li`, `Lw2` — 100 kHz, 2 ms baseline.
  - Start at uptime 200 s in `m2`, with OLED ready. BMI323/BMM350/BMP581 edge counts were 19,911/5,003/5,002 and sample counts were 19,901/5,002/5,002. Misses were 10/1/0. Sensor, battery gauge, and display I²C errors and Fusion skips and gaps were zero. One earlier OLED probe failed, and the last probe status was 0.
  - End at uptime 832 s, after 632 s. BMI323/BMM350/BMP581 added 62,976/15,834/15,826 samples, each matching its edge-count increase. Misses stayed at 10/1/0. There were zero new sensor, battery gauge, display, and OLED probe errors, and no Fusion skips or gaps. The OLED remained ready.
- [x] Uppercase `LI`, `Lw2` — 400 kHz, 2 ms.
  - Start at uptime 880 s in `m2`, with OLED ready. BMI323/BMM350/BMP581 edge counts were 87,661/22,037/22,028 and sample counts were 87,651/22,036/22,028. Misses stayed at 10/1/0 through the clock change. Sensor, gauge, and display errors and Fusion skips and gaps were zero. The OLED probe count stayed at one failure with last status 0.
  - End at uptime 1,293 s, after 413 s. BMI323/BMM350/BMP581 added 41,231/10,367/10,362 samples, each matching its edge-count increase. Misses stayed at 10/1/0. There were zero new sensor, gauge, display, or OLED probe errors, and no Fusion skips or timing gaps. The OLED remained ready.
- [x] Keep `LI`, send `Lw1` — 400 kHz, 1 ms. Panel and gauge errors reproduced.
  - Start at uptime 1,333 s in `m2`, with OLED ready. BMI323/BMM350/BMP581 edge counts were 132,795/33,385/33,371 and sample counts were 132,785/33,384/33,371. Misses stayed at 10/1/0. Sensor, gauge, and display errors and Fusion skips and gaps were zero. The OLED probe count stayed at one failure with last status 0.
  - End at uptime 1,741 s, after 408 s. Display transfer errors increased by 19 and battery gauge errors by 14. The firmware repeatedly recovered the OLED, and the last OLED probe status was 0 with no additional probe failures. Sensor misses stayed at 10/1/0, sensor read errors and Fusion skips and gaps stayed at zero, and uptime continued on the same boot.
- [ ] `Li`, `Lw1` — 100 kHz, 1 ms.
  - A follow-up excerpt at 1 ms showed 26 cumulative OLED transfer errors, 18 gauge errors, OLED recovery messages, and BMI323 misses increasing to 14. The excerpt omitted the selected clock. The longest panel service reported was 13,402 µs, above the nominal 10 ms IMU period.
  - Use 2 ms for normal bring-up. The updated firmware defaults to 2 ms at both clocks and limits OLED recovery notices to one every 30 seconds.
  - Return-to-baseline snapshot at uptime 1,935 s, with 100 kHz and the 2 ms override selected. The OLED was ready and the gauge returned a reading. Cumulative counts were 49/1/0 sensor misses, 0/0/1 sensor read errors (BMP581 interrupt status, `-2`), 79 OLED errors, 19 gauge errors, and one OLED probe failure. The maximum acquisition time was 50,026 µs and the maximum panel service time was 14,107 µs. Use this snapshot as the starting point for checking whether errors recur at the restored settings.

If errors accumulate or a device stops reporting, save `i` before returning to `Li`, `Lw2`. After the comparison, send `Li` and `Lw0` to restore the 100 kHz automatic baseline.

- [x] Confirm the new default on hardware before Fusion bring-up. From uptime 22 s to 278 s at 100 kHz and the 2 ms default, BMI323/BMM350/BMP581 added 25,485/6,407/6,405 samples, each matching its edge-count increase. Startup misses stayed at 10/1/0. Sensor, gauge, and display I²C errors and Fusion skips and gaps stayed at zero. The OLED stayed ready, with one startup probe failure and last probe status 0.

#### Fusion and firmware checks

- [x] Verify the [Fusion test sketch](MediBrick_Activity_Fusion_Test/MediBrick_Activity_Fusion_Test.ino) at rest. The supplied log showed 99.7 Hz IMU and 24.9 Hz magnetometer with zero misses, read errors, Fusion skips, or gaps. With `startup=0` and `moving=0`, yaw ranged from 137.32° to 137.35°, magnetic feedback was used, and gravity-removed acceleration stayed within 0.074 m/s² of zero on all three axes.
- [ ] Make a level 90° turn, check heading direction and magnitude, then test roll and pitch signs. Use `z` to mute streaming and `s` for settled snapshots. Record magnetic disturbance and recovery using `mag_used` and yaw.
  - First level turn of about 90° changed yaw from 137.18° to 103.99° (−33.19°). Roll and pitch stayed near their starting values, `mag_fresh=1` and `mag_used=1` at both endpoints, and acquisition and Fusion error counters stayed at zero. Repeat with a physical right-angle reference and capture the return heading before changing the calibration or axis map.
  - Follow-up turns in both directions still gave uneven yaw steps. In capture order, the wrapped changes were −35.98°, +56.70°, +43.59°, +16.62°, −55.11°, and −48.64°. All snapshots had fresh magnetic feedback and zero acquisition or Fusion errors. Repeat one level 90° turn each way using `d` before and after each turn to compare integrated body Z gyro, fused yaw, and the endpoint magnetic field.
  - Layout review against the Bosch package drawings agrees with the current native-to-body maps: BMI323 `(x, -y, -z)`, BMM350 `(x, y, z)`. The BMM350's adjacent 2.2 µF CRST capacitor C12 has unverified magnetic properties. If the gyro turn is correct, check installed-board magnetic offsets and field magnitude across multiple orientations and power conditions before changing the axis maps or parts.
  - A level 90° counterclockwise turn measured −88.78° on integrated body Z gyro with zero gyro gaps. Fused yaw moved from 104.35° to 40.26° (−64.09°). Native and body magnetic field magnitudes fell from 83.27 to 51.78 µT. Repeat clockwise over the same marked positions and collect a level heading sweep to check whether the magnitude changes repeat at the same orientations.
  - At the next turn start, the field was again close to the original vector: `(-19.88, -76.75, +28.66) µT`, magnitude 84.31 µT, versus 83.27 µT initially. Fused yaw was 130.68°, 26.33° above the first start. The reverse gyro angle and the time allowed for yaw to settle are still open.
  - The return turns measured +88.58° and −88.95° on the gyro, both with zero gaps. The center position repeatedly measured about 84 µT, while the 90° positions on either side measured 54.04 and 86.08 µT. Their native horizontal field directions were only about 61° apart despite the positions being about 180° apart. At the center, fused yaw was once again near 105° on a stationary snapshot but was 65.15° at the end of the last turn. Collect multi-orientation BMM350 samples on the assembled brick for calibration before judging absolute yaw accuracy.
- [ ] In Activity Firmware `m2`, send `Qz` to zero pressure and altitude. Move to a higher floor and use `Q` to check for lower relative pressure and positive relative altitude. Return to the starting height and check both readings approach zero. Send `Qa` to restore absolute readings.
- [ ] Verify timestamped sensor and Fusion output over USB with the assembled board. Open USB after startup and confirm `i` still shows the boot report alongside live sensor health. Confirm orientation and magnetic disturbance handling, then verify GNSS and BLE.
- [ ] Change BMI323 and BMM350 settings over USB on the assembled board. Verify the effective settings, save and power-cycle to check flash restore, then clear the saved profile and confirm defaults at the next boot.
- [ ] With the GNSS antenna fitted, verify the D10 switched rail starts off, `G1` acquires an outdoor fix, and `G0` and reboot shut down UART and the receiver. Compare NAV-PVT rate, timestamps, and USB fix fields.
- [ ] Connect from SerialUI over BLE. Verify command replies and telemetry with USB connected, reconnect after a radio mode change, and check that a saved BLE name, mode, and power survive reboot.
- [ ] On the assembled board, verify `m0`–`m4`, `.`, `>`, `<`, and saved `A0`/`A1`. Confirm that `z` controls telemetry independently and D10 stays low at boot with saved `m3` or `m4`.
- [ ] Verify that D12 sleeps only after release and wakes on the next press. With the battery connected, measure D10, the main GNSS rail, `V_BACKUP`, and battery current in deep sleep. Confirm that `V_BACKUP` stays near 3 V and that the main GNSS rail stays off after wake until `G1`.
- [ ] Verify the Status, Pressure, Fusion, GNSS, and Battery OLED pages. Check pressure zeroing, Fusion angles and magnetic heading, GNSS `UNLOCKED` and `LOCKED` outdoors, and a missing or faulted I²C sensor. Compare gauge voltage with a meter. Check that a tap advances one page, a hold shows the release prompt, and the OLED goes dark in sleep.
- [ ] Record final results for sensor-only and MAX-M10S operation. Record RTK correction results when a ZED-F9P assembly is available.

#### Acquisition timing and I²C follow-up

Use the [firmware comparison](../../Firmware_Comparison.md) to guide the I²C investigation.

- [ ] Capture the baseline after startup at 100 kHz I²C in `m2`. Use BMI323 at 100 Hz and BMM350/BMP581 at 25 Hz. Run each condition for 60 seconds with telemetry off, USB only, BLE only, and both. Repeat in `m4` with the GNSS antenna fitted and NAV-PVT arriving. Record the mode, rates, and telemetry decimation for every run.
- [ ] Take `i` before and after each run. Record per-sensor interrupt, accepted-sample, miss, and read-error deltas, along with observed rates, sample age, maximum acquisition service time, Fusion timing gaps, and per-link telemetry drops. The maximum service time is cumulative since boot. Use a fresh boot for each condition when comparing those maxima. Check for periods near 10 ms on BMI323 and 40 ms on BMM350/BMP581. If the counters leave the cause unclear, capture SDA/SCL and D5/D6/D9 with a logic analyzer or temporary timing instrumentation to measure the longest I²C transactions and data-ready-to-read latency.
- [ ] Repeat the intended operating profile with the OLED connected. Switch pages during streaming and record maximum panel service time, acquisition misses, and sensor read errors. Compare those measurements with the OLED disconnected.
- [ ] Decide whether the current I²C implementation meets the expected sample rates and leaves margin before the next data-ready event under the intended load. Investigate recurring sensor misses, read errors, or Fusion gaps. If only transport drops increase, adjust telemetry decimation or link settings. If acquisition misses deadlines, use the captures to choose a change. To test the clock on verified wiring, compare `Li` at 100 kHz against `LI` at 400 kHz with the sample rates held fixed. Other options include a shorter transaction timeout, bounded retries, or BMI323 FIFO batching.
- [ ] If an I²C change is needed, change one factor at a time and repeat the baseline and intended operating profiles. Compare rates, deadline margin, misses, and errors before choosing the production settings.

#### Battery current and main-loop throttling

- [ ] Measure whole-brick current at the battery input with USB unplugged. Use the same board, battery voltage range, OLED page, I²C clock, and sensor rates for the baseline and any candidate build. Use a meter or power analyzer that can resolve deep-sleep current and handle active peaks. Log battery voltage and average current for each run, plus peak current if the instrument can capture it.
- [ ] Measure the baseline with the current firmware. Keep the battery connected through the current-measurement cable for the whole sequence. Repeat the sequence three times and log battery voltage and average current for each state.
  - [ ] **Awake with measurement off.** Connect USB and open the serial monitor. Send `za`, `Lb`, `G0`, and `m0`, one command per line. These turn off telemetry on both links, stop BLE, turn off GNSS, and select measurement-off mode. Use `i` to confirm the state. Unplug the USB cable from the Feather, let the current settle, then record a 60-second average. The firmware stays awake in `m0`.
  - [ ] **Awake with sensors running.** Reconnect USB. Send `za`, `Lb`, `G0`, and `m2`, one command per line. Use `i` to confirm AHRS and barometer acquisition is running. Keep the OLED on the same page. Unplug the USB cable again, let the current settle, then record a 60-second average.
  - [ ] **Deep sleep.** With the USB cable still unplugged, hold D12 for at least two seconds and release it. Wait for the OLED to go dark and the current to settle, then record the deep-sleep current. Press D12 again to wake before repeating the sequence.
- [ ] Repeat the active measurement with the usual battery-powered workload, including BLE connected and streaming if used and GNSS with a settled outdoor fix if used. Measure acquisition before the first fix separately if it matters to runtime. Take `i` snapshots in a separate run with the same settings when USB is needed for diagnostics. For a BLE workload, take snapshots over BLE outside the current averaging interval.
- [ ] Record per-core busy percentages, main-loop passes per second, sensor sample rates and counter deltas, Fusion timing gaps, and telemetry drops from `i`. If calibration is part of the intended workload, also log current through one complete `C1` capture, fit, and save. Record the heap low-water mark and largest free block before and during capture and after saving.
- [ ] If baseline active current warrants an experiment, build a candidate that blocks for one FreeRTOS tick only when there is no pending foreground work and acquisition timing allows it. Repeat the same profiles with the baseline, candidate, and baseline again. Under the intended load, also check command responsiveness, OLED page changes, sleep and wake, and calibration capture and save.
- [ ] Adopt throttling only if the battery-current reduction is repeatable, exceeds measurement variation, and is useful for the expected time spent in that operating mode. Require comparable sensor rates and latency, no added recurring misses or read errors, no new Fusion gaps or telemetry drops, and normal command and display response. Keep the current scheduling if the candidate fails those checks.
