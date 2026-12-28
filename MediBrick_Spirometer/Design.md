# Test for Firmware development for Spirometer

## Goal

- MediBrick_Spirometer_Pressure_Test
- MediBrick_Spirometer_SFM3300D_Test
- Spirometer_Firmware

## SFM3300-D flow driver

The installers use the [UUtzinger fork](https://github.com/uutzinger/arduino-i2c-sfm3000) of the [Sensirion SFM3000 Arduino driver](https://github.com/Sensirion/arduino-i2c-sfm3000) with [Sensirion Core](https://github.com/Sensirion/arduino-core).

The SFM3300-D uses I²C address `0x40` and reports air flow in standard liters per minute as `(raw - 32768) / 120`. The driver waits 100 ms for power-up, starts continuous flow measurement, waits 100 ms and discards the first read, then waits 100 ms and reissues the start command. The first read may be NACKed. Subsequent reads request both data bytes and the CRC byte. The caller receives a flow value only when the complete frame passes CRC.

The sensor updates every 500 µs. The fork removes the fixed 1 ms delay from each continuous read, and the caller controls polling. The test requests data every 500 µs at 400 kHz. The I²C clock, scheduling, transfer failures, and serial output affect the achieved rate. See the [SFM3300-D datasheet](https://sensirion.com/media/documents/8ECF0D28/62D13110/Sensirion_Datasheet_SFM3300-AW_SFM3300-D.pdf) and [SFM3xxx I²C functional description](https://sensirion.com/media/documents/BE7405C4/62D13098/Sensirion_I2C_Functional_Description_SFM3xxx.pdf).

### Shared I²C bus

Sensirion Core uses the `TwoWire` instance supplied by the firmware and leaves the clock configuration to the caller. The SFM3300-D (`0x40`), MAX17048 battery gauge (`0x36`), and SSD1306 OLED (`0x3C`) in the original Spirometer sketch have distinct addresses and support 400 kHz. A combined sketch compiled for the Feather ESP32-S3 with all three drivers on `Wire`. [Sensirion Core source](https://github.com/Sensirion/arduino-core/blob/main/src/SensirionI2CCommunication.cpp) · [MAX17048 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX17048-MAX17049.pdf) · [Adafruit SSD1306 source](https://github.com/adafruit/Adafruit_SSD1306/blob/master/Adafruit_SSD1306.cpp)

Initialize `Wire` at 400 kHz and pass `400000` as both SSD1306 constructor clock arguments. By default the OLED driver uses 400 kHz for transfers and sets the shared clock to 100 kHz afterward. Pass `false` for the `periphBegin` argument to `display.begin()` when the firmware has already started `Wire`. [Adafruit SSD1306 API](https://adafruit.github.io/Adafruit_SSD1306/html/class_adafruit___s_s_d1306.html)

A full 128×32 OLED refresh sends 512 data bytes and takes at least 11.5 ms at 400 kHz, spanning roughly 23 flow update intervals. For captures that need every 500 µs update, defer display refreshes and battery reads until after the capture or give the flow sensor a dedicated bus. On MediBrick variants with the LC709203F gauge (`0x0B`), start the gauge in operating mode before other bus traffic. This gauge can stretch the clock. [SSD1306 transfer code](https://github.com/adafruit/Adafruit_SSD1306/blob/master/Adafruit_SSD1306.cpp) · [LC709203F datasheet](https://cdn-learn.adafruit.com/assets/assets/000/094/597/original/LC709203F-D.PDF#page=8)

### SFM3300-D bench test

Open [MediBrick_Spirometer_SFM3300D_Test](MediBrick_Spirometer_SFM3300D_Test/MediBrick_Spirometer_SFM3300D_Test.ino) on the Adafruit Feather ESP32-S3. D12 (GPIO12) enables the 5 V supply for the flow sensor and the 5 V side of the I²C level shifter. It starts low. D9 (GPIO9) reads the button with a pull-up. The button connects D9 to GND when pressed. The ELVH pressure sensor has its own 3.3 V supply. [Feather pinout](https://learn.adafruit.com/adafruit-esp32-s3-feather/pinouts)

Check for a short between the 5 V rail and GND with USB and battery disconnected. For the first powered check, leave the flow sensor unplugged. Open USB Serial at 115200 baud with **New Line** and send `B` to confirm the boost is off and I²C is idle. Send `B1` to drive D12 high and enable the supply. In DC voltage mode, measure between VDD and GND at the flow connector. Sensirion specifies 5.0 V ±5% (4.75–5.25 V) at the sensor. Send `B0` to drive D12 low, verify the rail stops supplying 5 V, and remove power before connecting the sensor. [SFM3300-D datasheet, section 2.1](https://sensirion.com/media/documents/8ECF0D28/62D13110/Sensirion_Datasheet_SFM3300-AW_SFM3300-D.pdf#page=3)

With the sensor connected, send `B1` to enable power, then `r` to initialize the sensor and start readings. The sketch prints up to 20 timestamped flow samples and one statistics line per second. Send `?` for status and help. To recover from a sensor lockup, send `B0`, wait for the rail to discharge, then send `B1` and `r`.

### Task List Flow Driver

- [x] Create the SFM3000 driver fork under `uutzinger`.
- [x] Remove the 1 ms read delay and add the SFM3300-D startup sequence and flow conversion.
- [x] Investigate Sensirion Core compatibility with the MediBrick battery gauge and OLED on the shared I²C bus.
- [x] Create the Feather ESP32-S3 SFM3300-D bench test.
- [ ] Verify cold startup, zero flow and signed response with airflow in both directions, and the sustained read rate on the physical sensor.
- [ ] Measure flow read gaps and errors on the shared I²C bus with the battery gauge and OLED active.

## ELVH pressure driver

The `UUtzinger_ELVH` Arduino library uses the caller's `TwoWire` bus and returns pressure, internal sensor temperature, and status from each read. Configure the 7-bit address, calibrated pressure endpoints, and transfer function from the full ordering code. For `ELVH-M100D-HRND-I-N2A4`, use `0x28`, −100 to +100 mbar, and transfer function A. [Driver and example](https://github.com/uutzinger/UUtzinger_ELVH) · [ELVH datasheet](https://www.allsensors.com/hubfs/Product-Data-Sheets/DS-0376.pdf) · [Reference sketch](https://github.com/sinuo-zsn/Transparent-Pneumatic-Tactile-Sensors-for-Soft-Biomedical-Robotics/blob/main/All%20code/Arduino_I2C/ELVH_I2C_demo.ino)

### ELVH pressure bench test

With power off, fit the `ELVH-M100D-HRND-I-N2A4` in the **3.3 V pressure socket**. Install `UUtzinger_ELVH` with the MediBrick library installer and upload [MediBrick_Spirometer_Pressure_Test](MediBrick_Spirometer_Pressure_Test/MediBrick_Spirometer_Pressure_Test.ino) to the Adafruit Feather ESP32-S3. The sketch configures address `0x28` and a range of −100 to +100 mbar automatically. It runs `Wire` at 100 kHz. The pressure socket supplies 3.3 V by default. The sketch keeps the separate D12 flow regulator off.

Open USB Serial at 115200 baud. Send `?` for commands or `r` to retry initialization. The test prints pressure in mbar, internal sensor temperature in °C, and the raw counts at 10 readings per second. The once-per-second statistics report successful reads, stale frames, errors, and the most recent driver error in the interval. [Driver return codes](https://github.com/uutzinger/UUtzinger_ELVH/blob/main/API.md#return-codes)

1. Leave both ports at the same pressure. Check for a stable reading near 0 mbar, raw pressure counts near 8192, and no read errors.
2. Apply a small known pressure difference within the sensor's calibrated range. Check that the reading increases when the high-pressure port is above the low-pressure port. Reverse the pressure difference and check that the reading becomes negative.
3. Equalize the ports and check that the reading returns near its starting value.

### Task List Pressure

- [x] Publish a BMM350-style Arduino driver for the ELVH I²C variants and create the local `~/Documents/GitHub/UUtzinger_ELVH` checkout.
- [x] Create MediBrick_Spirometer_Pressure_Test.
- [ ] Run the ELVH zero, direction, and I²C checks on the physical Spirometer.

## Spirometer Firmware

- [x] Create the [Spirometer firmware skeleton](Spirometer_Firmware/Spirometer_Firmware.md) using Activity v2 startup, OLED and battery service, sleep, flash settings, and USB and BLE commands and queues. Use uptime and battery CSV to check both links.
    - [ ] Verify boot, OLED, battery, USB and BLE reporting, settings persistence, and D9 sleep and wake on the Spirometer hardware.
- [x] Wire the SFM3300-D driver into the firmware, report flow over USB and BLE, and show cached serial number, article number, and factory calibration in system information.
    - [ ] Verify the sensor identity, signed flow, and shared-bus poll timing in the firmware on the physical Spirometer.
- [x] Wire the pressure driver with defaults for `ELVH-M100D-HRND-I-N2A4` and add saved address (`Qa`) and transfer function (`Qt`) settings.
    - [ ] Verify default pressure readings and the engineering settings on the physical Spirometer.
- [x] Add pressure-only (`m1`), flow-only (`m2`), and combined (`m3`) acquisition. Save the selected mode with `Ps`.
- [x] Add command-started volume measurement. Integrate signed flow against elapsed sample time, track the volume extrema, and apply a user-supplied correction factor to all reported volume values.
    - [ ] Verify sensor selection with each operating mode and compare a completed capture against a known bench volume.

### Volume measurement

Use `VS` to start or resume continuous integration in a flow-enabled mode, `Vs` to hold, `V` for the latest result, and `Vz` to zero the trace. A saved `VS` starts integration when flow acquisition starts on boot. Quiet intervals leave the capture running. The 0.1 slm integration deadband also qualifies the flow direction, which must persist for 20 ms before a phase changes. [Firmware controls](Spirometer_Firmware/Spirometer_Firmware.md#breath-volume)

Integrate each valid flow sample with a trapezoid using `delta_us / 60000000` for the interval in minutes. The raw flow convention is positive exhalation and negative inhalation. Integrate the negative of the raw flow so inhalation raises the lung-volume trace and exhalation lowers it. At a flow reversal, include the volume at the interpolated zero crossing when updating the extrema. Gaps over 20 ms, a pause, or a mode change that disables flow interrupt a capture and preserve the partial result.

Tidal volume is the inhaled maximum minus the following exhaled minimum for the last completed breath. `Vc<factor>` scales the current, maximum, minimum, and tidal volume, with a default of `1.0`. The firmware retains unscaled values for recalculating a held result. `Ps` persists the factor and mode.

## Cleanup

- [x] Label BMI323, BMM350, BMP581, ELVH, and SFM3300-D in the [ESP32 I²C scan](../ESP32/MediBrick_I2C_Scan/MediBrick_I2C_Scan.ino). At 115200 baud, send `?` for help, `r` or `f` to scan at 100 or 400 kHz, and `+` or `-` to enable or disable the Spirometer's D12 boost and rescan. Expect `0x28` for the ELVH and `0x40` for the powered SFM3300-D. The scan checks for an address response. Use the pressure and flow bench sketches to verify measurements.
