## Activity Brick v2 Driver and Firmware

See the [board and driver specifications](Specifications.md) and [development tasks](TaskList.md). Install the Arduino libraries with the [Bash](../../install_libraries.sh) or [PowerShell](../../install_libraries.ps1) script in the repository root.

### BMI323 IMU

The installers use the MediBrick Arduino wrapper around Bosch’s BMI3XY SensorAPI. It accepts a caller-configured I²C bus, reads accel and gyro together, and preserves valid zero gyro samples. [UUtzinger_BMI323](https://github.com/uutzinger/UUtzinger_BMI323) · [Bosch BMI323 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi323-ds000.pdf)

### BMM350 Magnetometer

The installers use the MediBrick Arduino wrapper around Bosch’s SensorAPI. This gives MediBrick control of the shared bus and lets the firmware distinguish a failed read from a valid magnetic sample. [UUtzinger_BMM350](https://github.com/uutzinger/UUtzinger_BMM350) · [Bosch BMM350 SensorAPI](https://github.com/boschsensortec/BMM350_SensorAPI)

### Barometer BMP581

[Bosch Sensortec BMP581](https://www.bosch-sensortec.com/en/products/environmental-sensors/pressure-sensors/bmp581)

The installers use the MediBrick fork of SparkFun's Arduino library. It accepts a caller-configured `TwoWire` bus, exposes Bosch status codes, and returns `BMP5_E_COM_FAIL` on incomplete I²C reads. If v2 needs FIFO, verify the largest burst against the target’s `Wire` buffer. [MediBrick BMP581 fork](https://github.com/uutzinger/Arduino_BMP581) · [Bosch BMP5 SensorAPI](https://github.com/boschsensortec/BMP5_SensorAPI)

### GNSS MAX-M10S

Standard GNSS assembly option [u-blox MAX-M10S-00B](https://www.u-blox.com/en/product/max-m10-series?legacy=Current)

Library

[sparkfun/SparkFun_u-blox_GNSS_v3](https://github.com/sparkfun/SparkFun_u-blox_GNSS_v3)

### RTK GNSS ZED-F9P

RTK GNSS assembly option [u-blox ZED-F9P-05B](https://www.u-blox.com/en/product/zed-f9p-module) (mutually exclusive with MAX-M10S)

Library

[sparkfun/SparkFun_u-blox_GNSS_v3](https://github.com/sparkfun/SparkFun_u-blox_GNSS_v3)

## IMU Fusion

The installers include the Arduino fusion and motion library. It combines x-io Fusion with pyIMU motion and calibration methods. The calibration guide records the MediBrick mounting maps. [UUtzinger_Fusion](https://github.com/uutzinger/UUtzinger_Fusion) · [Calibration guide](https://github.com/uutzinger/UUtzinger_Fusion/blob/main/Calibration.md)
