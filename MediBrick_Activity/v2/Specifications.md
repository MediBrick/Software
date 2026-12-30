# Activity Brick v2 specifications

Review draft for the Adafruit Feather ESP32-S3. See the [hardware design](https://github.com/MediBrick/IMU_Brick/blob/main/v2/Activity%20Brick%20V2%20Design.md) and [development tasks](Activity_Firmware/TaskList.md).

## Board pins

Proposed wiring from Activity Brick J1 to the standard Adafruit Feather ESP32-S3. The Feather labels refer to the header silkscreen. Use the [shared board configuration](ActivityBrickV2Board.h) for pin assignments and bring-up settings. Select the populated GNSS receiver and enable optional signals only when their wiring and hardware are present. [Adafruit pinout](https://learn.adafruit.com/adafruit-esp32-s3-feather/pinouts) · [Arduino pin definitions](https://github.com/espressif/arduino-esp32/blob/master/variants/adafruit_feather_esp32s3/pins_arduino.h)

| J1 | Pin name | Function | Feather pin | MAX-M10S build |
|---:|---|---|---|---|
| 1 | GND | Common ground | GND | **Connect** |
| 2 | SDA | Shared Bosch sensor I²C data | SDA (GPIO3) | **Connect** |
| 3 | SCL | Shared Bosch sensor I²C clock | SCL (GPIO4) | **Connect** |
| 4 | 323 | BMI323 INT1, data-ready | D5 (GPIO5) | **Connect** |
| 5 | 323 | BMI323 INT2 | A3 (GPIO15) | Optional |
| 6 | 350 | BMM350 data-ready | D6 (GPIO6) | **Connect** |
| 7 | 581 | BMP581 data-ready | D9 (GPIO9) | **Connect** |
| 8 | RXD | GNSS primary UART, receiver RX | TX (GPIO39) | **Connect** |
| 9 | TXD | GNSS primary UART, receiver TX | RX (GPIO38) | **Connect** |
| 10 | EN | GNSS power enable, active high | D10 (GPIO10) | **Connect** |
| 11 | INT | GNSS EXTINT input | A4 (GPIO14) | Optional |
| 12 | RST | GNSS reset, active low | D11 (GPIO11) | Optional bench reset |
| 13 | SAF | GNSS SAFEBOOT recovery input | A5 (GPIO8) | Open and R12 unpopulated |
| 14 | RX2 | ZED UART2, receiver TX2 | A0 (GPIO18), host RX | Open |
| 15 | TX2 | ZED UART2, receiver RX2 | A1 (GPIO17), host TX | Open |
| 16 | RTK | ZED RTK status output | A2 (GPIO16) | Open |
| 17 | 3V3 | 3.3 V supply for the sensor circuitry | 3V | **Connect** |
| 18 | BAT | Battery supply for GNSS power management | BAT | **Connect** |
| — | Power button | Screen select, deep-sleep control, and wake | D12 (GPIO12) | **Connect** a momentary button to GND |
| — | Optional SSD1306 OLED | 128×32 status and battery display at I²C address `0x3C` | SDA, SCL, 3V and GND | Optional |
| — | PPS | GNSS time pulse from TP4 on MAX-M10S or TP7 on ZED | SCK (GPIO36), input | Optional test-pad wire if SPI is unused |

- Use BMI323 INT1 for the first build. If FIFO is added later, INT1 can serve as the watermark interrupt. Wire INT2 to A3 if convenient and enable it when firmware needs a separate interrupt line.
- ZED fits on the same Feather. Use UART1 on the Feather TX/RX header and reserve A0/A1 for UART2 and A2 for RTK status. J1 pin 14 comes from the receiver's TX2, and pin 15 goes to its RX2. Wire pin 15 for corrections into ZED and pin 14 if the host also needs UART2 return data. [ESP32-S3 UART routing](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/uart.html)
- J1 EN uses D10 to control GNSS power. Keep the GNSS reset GPIO high-impedance except when pulling reset low. Before switching receiver power off, set the connected GNSS signal pins to high impedance with pulls disabled. Enable SAFEBOOT only for service assemblies with the recovery link populated.
- Reserve Feather D12 for active-low RTC wake. Hold for two seconds and release to enter sleep. Hold D10 low through deep sleep and keep the main GNSS rail off after wake until explicitly requested. U3 supplies `V_BACKUP` independently of D10. [ESP32-S3 deep-sleep wake sources](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/system/sleep_modes.html)
- Use the Feather's onboard MAX17048 at `0x36` to read battery voltage and charge. The optional display shares the sensor bus. Use only its power and I²C connections so the display's own buttons do not occupy sensor or wake pins. [Feather battery monitor](https://learn.adafruit.com/adafruit-esp32-s3-feather/battery-monitor-max17048) · [128×32 OLED interface](https://learn.adafruit.com/adafruit-oled-featherwing/pinouts)

## First bring-up settings

Start the shared sensor I²C bus at **100 kHz**. Bring up one device at a time by polling its status, checking its ID and settings, then streaming samples. Enable its data-ready interrupt once polling works. These are bench defaults. Choose production rates after measuring the combined build.

| Device | Initial rate and settings | Datasheet maximum | First-build interrupt |
|---|---|---|---|
| BMI323 | 100 Hz accel and gyro, low-power mode, 4× averaging on both channels, ±4 g and ±500 °/s, FIFO off | 400 Hz in low-power mode, 6.4 kHz each for accel and gyro in normal or high-performance mode (100kHz-i2c < 650Hz, 400kHz-i2c < 2,600Hz) | INT1 → D5. Map gyro data-ready only. Read all six axes in one burst after both sensors report fresh data. Keep INT2 disabled. |
| BMM350 | 25 Hz, normal mode, 4× averaging | 400 Hz in normal mode at 1× averaging, 100 Hz at the planned 4× | INT → D6. Latched data-ready. |
| BMP581 | 25 Hz, normal mode, 8× pressure and 1× temperature oversampling, IIR bypass, FIFO off. Verify effective oversampling. | 480 Hz in continuous mode, 240 Hz in normal mode at 1× pressure and temperature, 140 Hz in normal mode at the planned 8×/1× | INT → D9. Data-ready only. |
| MAX-M10S | 1 Hz navigation updates over UART1 | 25 Hz single-constellation in high-performance mode. With default GPS + Galileo + BeiDou B1I, 3 Hz in default mode or 12 Hz in high-performance mode. | No GNSS interrupt needed. PPS on SCK is optional for timing checks. |

The datasheet rates describe individual devices. Sustainable rates on the shared I²C bus and GNSS UART depend on transport and firmware timing and will be measured separately.

- Configure the three sensor interrupts as active-high, push-pull signals and trigger on rising edges. Use pulses for BMI323 and BMP581. Latch BMM350 data-ready until the foreground read because its pulsed status clears after 1.25 ms. Each handler captures the host timestamp and increments a counter. One acquisition task services the shared I²C bus and publishes fresh samples. Keep polling available as a selectable test mode.
- With all three sensors running, record edge counts, successful reads, missed samples, and bus errors over a 60-second run. Check for periods near 10 ms (BMI323) and 40 ms (BMM350/BMP581). Repeat with GNSS running. Decimate USB output if printing affects acquisition timing. Evaluate 400 kHz or BMI323 FIFO if acquisition misses deadlines.

See the [BMI323 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi323-ds000.pdf), [BMM350 datasheet, Table 5](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmm350-ds001.pdf#page=15), [BMP581 datasheet, Table 7](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp581-ds004.pdf), and [MAX-M10S datasheet, Tables 1–3](https://content.u-blox.com/sites/default/files/MAX-M10S_DataSheet_UBX-20035208.pdf#page=4).

## Dependencies

Drivers shall utilize
- UUtzinger_logger

Firmware shall utilize
- UUtzinger_logger
- UUtzinger_RingBuffer for sample buffering in the acquisition layer
- UUtzinger_BLESerial
- UUtzinger_Fusion

Interrupt-driven test sketches may also use `UUtzinger_RingBuffer` to buffer samples for serial output.

## Shared driver and test requirements

- The sketch or firmware owns the sensor `TwoWire` bus, pins, and clock. Each driver accepts the configured bus and address, keeps per-device state, and preserves vendor error codes. A synchronous read returns one fresh sample after a complete transfer, a no-new-data status, or an error. The caller owns sample buffering and dropped-sample handling.
- Keep one flashable Arduino hardware-test sketch per device under Activity v2, alongside the final firmware. Library examples live in the library repos and can share the same code. Each test prints the detected device, active settings, readings with units, measured rate where relevant, and errors over USB serial.
- Include selectable polling and data-ready interrupt modes in the BMI323, BMM350, and BMP581 hardware-test sketches. In interrupt mode, the handler timestamps and counts edges. The acquisition code reads the sensor outside the handler and can queue complete samples for USB output. Report interrupt counts, successful reads, and any queue drops.

## BMI323 IMU

**Driver.** Create `UUtzinger_BMI323` around Bosch BMI3XY SensorAPI. Support I²C at the board address `0x68`, chip ID, reset, explicit accel/gyro ranges and output rates, data-ready status and interrupt configuration, and a paired accel/gyro read from one register burst. Return acceleration in g and angular rate in °/s. Preserve valid zero-rate gyro readings. Define how the acquisition time is captured. Add FIFO and watermark support only if the firmware needs batching. [Bosch BMI3XY SensorAPI](https://github.com/boschsensortec/BMI3XY_SensorAPI)

**MediBrick test program**

- Verify chip ID and configuration readback. Stream paired XYZ accel and gyro samples with timestamps, measured rate, and error counters.
- Hold the board in six orientations to verify axis signs and approximately 1 g at rest. Rotate about each axis to verify gyro response and sign. Check near-zero rates at rest.
- Verify data-ready on the selected INT pin and compare edge count with the measured sample rate. If FIFO is added, check watermark, ordering, overflow reporting, and reads across the I²C transaction limit.

## BMM350 magnetometer

**Driver.** Create `UUtzinger_BMM350` around Bosch BMM350 SensorAPI. Support I²C at `0x14`, chip ID, Bosch initialization and magnetic reset, configurable sample rate and averaging, and data-ready status and interrupt configuration. Return factory-compensated XYZ in µT and die temperature in °C. Apply board-axis mapping and installed-board hard-iron and soft-iron calibration in the acquisition/fusion layer. [Bosch BMM350 SensorAPI](https://github.com/boschsensortec/BMM350_SensorAPI)

**MediBrick test program**

- Verify chip ID, initialization after power-up and reset, and data-ready rate. Stream XYZ, field magnitude, die temperature, and read errors.
- Rotate the assembled brick about all three axes away from nearby steel. Check axis signs, smooth response, and repeatability. Capture calibration data and compare field offset with GNSS and Wi-Fi idle and active.
- Verify the INT pin and confirm that an unavailable sensor is reported as a failed read.

## BMP581 barometer

**Driver.** Fork SparkFun's BMP581 library and retain its API and Bosch core initially. At the board address `0x46`, reject incomplete I²C reads with `BMP5_E_COM_FAIL`. Keep pressure in Pa and die temperature in °C. Use the existing filter, oversampling, rate, and interrupt controls. Check effective oversampling at the selected rate. Evaluate a Bosch core update only if required. [SparkFun BMP581 source](https://github.com/sparkfun/SparkFun_BMP581_Arduino_Library)

**MediBrick test program**

- Verify chip ID and initialize after a power cycle. Stream pressure and temperature with measured rate and error counts. Check steady readings and effective oversampling.
- Raise and lower the brick to verify the pressure trend. Verify data-ready on `INT_BMP581` and check that an incomplete transfer reports an error. Use volatile settings for normal bench tests.

## GNSS receiver variants

**Integration.** Use SparkFun u-blox GNSS v3 for both assembly options. Use the populated host UART and the board's `GNSS_EN` power sequence. Activity firmware starts with GNSS power off and enables it only on explicit request. Select the receiver in the board configuration and track fix validity and age. Follow the hardware design's shutdown sequence, including placing host interface pins in high impedance before cutting receiver power. [SparkFun u-blox GNSS v3](https://github.com/sparkfun/SparkFun_u-blox_GNSS_v3)

### MAX-M10S

**MediBrick test program**

- Verify UART detection and receiver firmware version. Outdoors with the intended antenna, check UTC, position, fix state, satellite count, and update rate. Check PPS where accessible.
- Exercise `GNSS_EN` through shutdown and wake. Verify UART communication and fix acquisition resume. Report wiring or configuration errors separately from a receiver that is tracking with no fix yet.

### ZED-F9P

**MediBrick test program**

- Repeat the UART1, outdoor fix, PPS, and power-cycle checks on the ZED assembly.
- Feed a known-good RTCM stream into UART2. Report correction reception and RTK float/fixed status. Check `RTK_STAT` against the reported state and observe status after corrections stop.

## Fusion and firmware

- Use x-io Fusion for AHRS and gyro bias estimation. Apply calibration in each sensor's native frame, then rotate BMI323 acceleration and gyro with a shared mount map and BMM350 magnetic field with its own mount map. Keep the maps in the board configuration and verify their signs on the assembled brick. Body axes are X forward, Y right, Z down. In Earth NED, gravity points along +Z. Pass accelerometer specific force in g (about −1 g on body Z when level and still), gyro in °/s, and magnetic field in µT. Use IMU acquisition timestamps and expire magnetic readings after 80 ms by default. Report body-to-NED orientation. [x-io Fusion](https://github.com/xioTechnologies/Fusion/tree/1c688c3e924e22b3173c4475b334a9f2cf48f551)
- Port pyIMU Motion's gravity removal, stationary bias and zero-velocity handling, drift estimation, trapezoidal integration, and circular heading average. Output acceleration, velocity, and relative position in SI units. Rotate body acceleration into NED using the corrected pyIMU 1.0.5 transform. Firmware supplies the motion flag. [pyIMU Motion](https://github.com/uutzinger/pyIMU/blob/6e6b0da4ae2d96ade6a909fe6122cf6881445412/pyIMU/motion.py) · [1.0.5 regression](https://github.com/uutzinger/pyIMU/blob/6e6b0da4ae2d96ade6a909fe6122cf6881445412/tests/test_fusion.py)
- Verify known poses, the tilted-pose global acceleration regression, integration and zero velocity at rest, timestamp gaps, and stale or disturbed magnetic data. Use the synthetic Arduino example to measure update time on Feather, then repeat orientation and disturbance checks with the assembled sensors.
- Run the [Activity v2 Fusion test](MediBrick_Activity_Fusion_Test/MediBrick_Activity_Fusion_Test.ino) with the BMI323 and BMM350 interrupt lines connected. Check Euler angle signs on known turns, near-zero gravity-compensated acceleration at rest, and magnetic feedback during a disturbance and recovery. Check the measured sensor rates, dropped events, and optional relative motion output.
- Bring up timestamped sensor and fusion output over USB before adding GNSS and BLE. Follow the [Stethoscope firmware](../../MediBrick_Stethoscope/Stethoscope_Firmware/Stethoscope_Firmware.ino) for command and transport conventions. Define rates and telemetry format during integration review. Confirm the three sensors can run with GNSS absent, acquiring, or receiving corrections without stalling acquisition.
