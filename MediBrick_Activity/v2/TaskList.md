# Activity Brick v2 development tasks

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

- [x] Clone the existing [uutzinger/Arduino_BMP581](https://github.com/uutzinger/Arduino_BMP581) fork to `~/Documents/GitHub/Arduino_BMP581` and connect the SparkFun `upstream` remote. The upstream base is `073ce7c3ddc197f4a8ae406bd1150ff5d61a6af1`. The fork already has two commits that update the Bosch core and SPI handling.
- [x] Patch short-read handling and preserve the existing API. Verify full, empty, and partial transfers and recovery with a mocked I²C bus. Compile the basic I²C example for Feather ESP32-S3.
- [x] Add and compile the [MediBrick BMP581 test sketch](MediBrick_Activity_BMP581_Test/MediBrick_Activity_BMP581_Test.ino) for Feather ESP32-S3 with polling and data-ready interrupt modes.
- [ ] Flash the BMP581 sketch and verify steady readings, elevation response, effective configuration, and D9 interrupts on the board. Exercise the selected FIFO burst size if firmware will use FIFO.

## MAX-M10S

- [x] Keep SparkFun GNSS v3 and define the MAX-M10S UART and power settings in the [shared board configuration](ActivityBrickV2Board.h).
- [x] Add and compile the [MediBrick MAX-M10S test sketch](MediBrick_Activity_MAX_M10S_Test/MediBrick_Activity_MAX_M10S_Test.ino) for Feather ESP32-S3.
- [ ] Flash the MAX-M10S test sketch and record UART detection, outdoor fix, PPS where wired, and power-cycle results.

## ZED-F9P

- [ ] Keep SparkFun GNSS v3. Configure UART1, UART2 correction input, power control, and `RTK_STAT` in the board profile.
- [ ] Add and flash the ZED-F9P test sketch. Verify the standalone fix first, then feed RTCM and record RTK status and correction-loss behavior.

## UUtzinger_Fusion

- [x] Review [x-io Fusion](https://github.com/xioTechnologies/Fusion) and [pyIMU 1.0.5](https://github.com/uutzinger/pyIMU/tree/6e6b0da4ae2d96ade6a909fe6122cf6881445412), including local generated C changes. Use x-io for AHRS and port the pyIMU Motion methods and corrected body-to-Earth regression.
- [x] Create the local `UUtzinger_Fusion` repository. Import x-io Fusion 1.3.4 with its license, add Arduino metadata, and compile the example for Feather ESP32-S3.
- [x] Implement and document NED axes, input units, sample and magnetic timing, and allocation-free updates. Run host checks for known poses, body and Earth acceleration, motion, timestamps, and magnetic rejection.
- [x] Add pyIMU-style inertial and magnetic calibration helpers and a sensor-to-body axis map. Verify the formulas and rotation signs on the host and document the synthetic alignment example.
- [x] Create [uutzinger/UUtzinger_Fusion](https://github.com/uutzinger/UUtzinger_Fusion) and publish the initial library commit `d49f72e` on `main`.
- [ ] Run the synthetic example on Feather ESP32-S3 and record update time and runtime memory. Repeat with calibrated sensor input after board alignment. Rerun the reference checks after any optimization.

## Installers and integration

- [x] Switch both root installers to the patched BMP581 fork. Verify that clean SparkFun checkouts can fast-forward in place and compile the Activity v1 and v2 BMP581 sketches against the migrated library.
- [x] Publish the Arduino BMI323 (`59f1edb`) and BMM350 (`095e165`) drivers on GitHub and switch both root installers to them. Verify both installs and an up-to-date rerun in a temporary Arduino sketchbook with Bash.
- [x] Add `UUtzinger_Fusion` to both root installers. Verify a clean Bash install from GitHub and an up-to-date rerun.
- [ ] Run the 60-second combined sensor timing check with GNSS off and on. Record interrupt and sample counts, sample periods, and bus errors before choosing production rates.
- [ ] Integrate `UUtzinger_Fusion` in the Activity v2 firmware with calibrated, timestamped BMI323 and BMM350 samples. Verify orientation and magnetic disturbance handling on the assembled board.
- [ ] Bring up the Activity v2 firmware with USB sensor and fusion output. Then integrate GNSS and BLE using the Stethoscope firmware conventions.
- [ ] Verify that the Feather D12 button enters deep sleep after release and wakes the host on the next press. Verify GNSS power shuts down and resumes with the host.
- [ ] Validate and record the final firmware results on the available assembly variants, including sensor-only operation, GNSS acquisition, and RTK corrections on the ZED assembly.
