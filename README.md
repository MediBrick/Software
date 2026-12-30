# Software

## 🔧 **Prerequisites**

MediBrick Firmware is optimized for ESP32 micro controllers.

- [♾️ Arduino IDE](https://www.arduino.cc/en/software/) is used to program the firmware onto the MediBrick.
    - In the IDE under Files -> Preferences -> Additional Board Managers URL add `,https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json` at the end of the field
    - Ctrl-Shift-B opens Board Manager: Select `esp32 by Espressif Systems`
        - Select the latest version but do *not* select release candidates (RC), alpha (a) and beta (b) versions.
    - If you use Adafruit ESP32 S3: under Tools menu select USB Mode: `Hardware CDC and JTAG`, Upload Mode: `UART / Hardware CDC`, Partition Scheme: `Default 3MB APP` and USB CDC on Boot: `Enabled` 
    - If you use Sparkfun ESP32 Thing Plus C use default board settings.
- [💻 SerialUI](https://github.com/uutzinger/SerialUI/releases/latest) is used to communicate with the MediBrick over USB or Bluetooth Low Energy Serial. When both Arduino IDE and SerialUI are running, you need to close the Arduino IDE Serial Monitor or Plotter tab in order to connect to MediBrick over USB with SerialUI. If you want to upload the Firmware with ArduinoIDE you need to close SerialUI USB connection.

- 🧰 Arduino Libraries are imported and needed to create the Firmware for the MediBricks. You can install them with these automated scripts:
    - [🐚 Unix Install Script](/install_libraries.sh)
    - [🪟 Windows Install Script](/install_libraries.ps1)

    and then execute on unix:
    ```sh
    ./install_libraries.sh
    ```
    or on Windows:
    ```powershell
    powershell -ExecutionPolicy Bypass -File install_libraries.ps1
    ```

    Linux / macOS (installs into `~/Arduino/libraries`), Windows (installs into `%USERPROFILE%\Arduino\libraries`)

    Rerun the installer after publishing a new BLESerial version tag to GitHub. It selects the newest stable tag, such as `2.2.0` or `v2.2.0`, and updates older Git installs.

    NimBLE-Arduino uses a tested commit from the MediBrick fork. The installers report newer stable upstream tags and keep using the tested pin. See [NimBLE upgrade and qualification](/MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md#nimble-upgrade-and-qualification).

## 🔌 **Firmware** & 📋 **Test Software**

- ESP32 (basic hardware tests)
    - [📋 ESP32 Hardware Test](/ESP32/Adafruit_FeatherS3_test/Adafruit_FeatherS3_test.ino) Will report if PSRAM is available, LED, Battery, BLE works.
    - [📋 I2C Scan](/ESP32/MediBrick_I2C_Scan/MediBrick_I2C_Scan.ino) Identifies MediBrick I²C devices and can enable the boost converter on legacy Spirometer wiring.
    - [📋 Display Test](/ESP32/MediBrick_Display_Test/MediBrick_Display_Test.ino) Tests the OLED and battery gauge.
    - [📋 Display, Battery & Deep Sleep Test](/ESP32/MediBrick_Display_DeepSleep_Test/MediBrick_Display_DeepSleep_Test.ino) Will test deep sleep and wake.
    - [📋 BlueTooth Low Energy Serial Test](/ESP32/BLESerial_comprehensive/BLESerial_comprehensive.ino) Will test maximum throughput.

- ECG & BIOZ ☐
    - [🔌 ECG & BIOZ Firmware](/MediBrick_ECG_BIOZ/MAX30001G_Firmware/MAX30001G_Firmware.ino)
    - [📖 Instructions for ECG & BIOZ Firmware](/MediBrick_ECG_BIOZ/MAX30001G_Firmware/MAX30001G_Firmware.md)
    - 📋 [Bench tests](/MediBrick_ECG_BIOZ/)
        - [N.A.](/MediBrick_ECG_BIOZ/)

- Spirometer ✓
    - [🔌 Spirometer Firmware](/MediBrick_Spirometer/Spirometer_Firmware/Spirometer_Firmware.ino)
    - [📖 Instructions for Spirometer Firmware](/MediBrick_Spirometer/Spirometer_Firmware/Spirometer_Firmware.md)
    - 📋 [Bench tests](/MediBrick_Spirometer/)
        - [SFM3300-D test](/MediBrick_Spirometer/MediBrick_Spirometer_SFM3300D_Test/)
        - [ELVH pressure test](/MediBrick_Spirometer/MediBrick_Spirometer_Pressure_Test/)

- Pulse Oximeter ☐
    - [🔌 Pulse Oximeter Firmware](/MediBrick_SpO2/AFE44XX_Firmware/AFE44XX_Firmware.ino)
    - [📖 Instructions for Pulse Oximeter Firmware](/MediBrick_SpO2/AFE44XX_Firmware/AFE44XX_Firmware.md)
    - 📋 [Bench tests](/MediBrick_SpO2/)
        - [N.A.](/MediBrick_SpO2/)

- Stethoscope ✓
    -  [🔌 Stethoscope Firmware](/MediBrick_Stethoscope/Stethoscope_Firmware/Stethoscope_Firmware.ino)
    - [📖 Instructions for Stethoscope Firmware](/MediBrick_Stethoscope/Stethoscope_Firmware/Stethoscope_Firmware.md)
    - 📋 [Bench tests](/MediBrick_Stethoscope/)
        - MediBrick_Stethoscope_ES8388_to_CSV: Prints the two-channel audio signal to the serial port for visualization with SerialUI application.
        - MediBrick_Stethoscope_ES8388_TestSound: Creates test tone in left and right channels for headphones.
        - MediBrick_Stethoscope_ES8388_to_Headphone: Plays the recorded sound to the headphone.
        - MediBrick_Stethoscope_PressureTest: Test the arm cuff pressure sensor.

- Activity ✓
    - [🔌 Activity Firmware for Feather ESP32-S3](/MediBrick_Activity/v2/Activity_Firmware/Activity_Firmware.ino)
    - [📖 Instructions for Activity Firmware](/MediBrick_Activity/v2/Activity_Firmware/Activity_Firmware.md)
    - 📋 [Bench tests](/MediBrick_Activity/v2/)
        - [BMI 323 test](/MediBrick_Activity/v2/MediBrick_Activity_BMI323_Test)
        - [BMM 350 test](/MediBrick_Activity/v2/MediBrick_Activity_BMM350_Test)
        - [BMP581 test](/MediBrick_Activity/v2/MediBrick_Activity_BMP581_Test)
        - [GNSS MAX M10S test](/MediBrick_Activity/v2/MediBrick_Activity_MAX_M10S_Test)
        - [Fusion test](/MediBrick_Activity/v2/MediBrick_Activity_Fusion_Test)
- Activity (legacy)
    - 📋 Individual test programs for each sensor are in [folder](/MediBrick_Activity/v1/)

- Temperature ✓
    - [🔌 Temperature Firmware for Thing Plus ESP32-C5](/MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.ino)
    - [📖 Instructions for Temperature Firmware](/MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md)
    - 📋 [Bench tests](/MediBrick_Temperature/)
        - [N.A.](/MediBrick_Temperature/)

- Environment ☐
    - Integrated firmware pending
    - 📋 [Bench tests](/MediBrick_Environment/)
        - [CO2 SCD4x test](/MediBrick_Environment/MediBrick_Env_CO2_SCD4x_Test)
        - [Humidity SHT test](/MediBrick_Environment/MediBrick_Env_Humidity_SHT_Test)
        - [PM Sen5X test](/MediBrick_Environment/MediBrick_Env_PM_SEN5x_Test)
        - [eVOC, eNOx, SGP41 test](/MediBrick_Environment/MediBrick_Env_VOC_NOx_SGP41_Test)
        - [CO, NOx, NH3, MiCS-6814 test](/MediBrick_Environment/)
        - [Neopixel test](/MediBrick_Environment/MediBrick_Env_NeoPixel_Test)

- DC PowerBrick ☐
    - [🔌 DRV8704 Firmware](/MediBrick_Power/DRV8704_Firmware/DRV8704_Firmware.ino)
    - 📖 Instructions for DC Power Brick need to be written.

## 🧰 Libraries

You can find the libraries original repository listed below. Items listed in bold are libraries created by the author. The installation scripts above will install them for you.

- General for all MediBrick Modules
    - [↗Git 📂 NimBLE-Arduino with the ESP32-C5 shutdown fix](https://github.com/uutzinger/NimBLE-Arduino/tree/medibrick-2.6.1-c5)
    - [↗Git 📂 ✓**BLESerial**](https://github.com/uutzinger/Arduino_BLESerial)
    - [↗Git 📂 ✓**RingBuffer**](https://github.com/uutzinger/Arduino_RingBuffer)
    - [↗Git 📂 ✓**Savitzky Golay**](https://github.com/uutzinger/SavitzkyGolayFilter)
    - [↗Git 📂 ✓**logger**](https://github.com/uutzinger/logger)
    - [↗Git 📂 Display SSD1306](https://github.com/adafruit/Adafruit_SSD1306)
    - [↗Git 📂 Display GFX](https://github.com/adafruit/Adafruit-GFX-Library)
    - [↗Git 📂 Adafruit BusIO](https://github.com/adafruit/Adafruit_BusIO)
    - [↗Git 📂 Battery MAX1704X](https://github.com/sparkfun/SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library)    
    - [↗Git 📂 Battery LC709203F](https://github.com/adafruit/Adafruit_LC709203F)
- ECG & BIOZ
    - [↗Git 📂 **MAX30001G**](https://github.com/uutzinger/Arduino_MAX30001G)
- Spirometer
    - [↗Git 📂 **SFM3300-D driver (UUtzinger fork)**](https://github.com/uutzinger/arduino-i2c-sfm3000)
    - [↗Git 📂 Sensirion Core](https://github.com/Sensirion/arduino-core)
    - [↗Git 📂 **ELVH pressure driver**](https://github.com/uutzinger/UUtzinger_ELVH)
- Pulse Oximeter
    - [↗Git 📂 **AFE44XX**](https://github.com/uutzinger/Arduino_AFE44XX)
- Stethoscope
    - [↗Git 📂 Audio Driver fork (ES8388 standby fix)](https://github.com/uutzinger/Arduino_AudioDriver/tree/fix/es8388-standby)
    - [↗Git 📂 **MPR**](https://github.com/uutzinger/Arduino_MPR)
    - [↗Git 📂 AudioTools (test sketches)](https://github.com/pschatzmann/arduino-audio-tools)
- Activity v1
    - [↗Git 📂 IMU ICM 20948](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary)
    - [↗Git 📂 **Barometric Pressure BMP581**](https://github.com/uutzinger/Arduino_BMP581)
- Activity v2
    - [↗Git 📂 ✓ **IMU Fusion**](https://github.com/uutzinger/UUtzinger_Fusion)
    - [↗Git 📂 XYZgeomag WMM2025](https://github.com/nhz2/XYZgeomag)
    - [↗Git 📂 ✓ **IMU Bosch Sensortec BMI 323**](https://github.com/uutzinger/UUtzinger_BMI323)
    - [↗Git 📂 ✓ **Magnetometer Bosch Sensortec BMM350**](https://github.com/uutzinger/UUtzinger_BMM350)
    - [↗Git 📂 Barometric Pressure BMP581](https://github.com/uutzinger/Arduino_BMP581)
    - [↗Git 📂 SparkFun u-blox GNSS v3 for MAX-M10S and ZED-F9P](https://github.com/sparkfun/SparkFun_u-blox_GNSS_v3)
- Temperature
    - [↗Git 📂 AudioTools](https://github.com/pschatzmann/arduino-audio-tools)
- Environment
    - [↗Git 📂 Neopixel](https://github.com/adafruit/Adafruit_NeoPixel)
    - [↗Git 📂 Barometric Pressure BMP581](https://github.com/uutzinger/Arduino_BMP581)
    - [↗Git 📂 Sensirion Core](https://github.com/Sensirion/arduino-core/)
    - [↗Git 📂 Particulate Matter SEN50](https://github.com/Sensirion/arduino-i2c-sen5x)
    - [↗Git 📂 CO2 SCD40 ](https://github.com/Sensirion/arduino-i2c-scd4x)
    - [↗Git 📂 Humidity, Temperature, SHT45](https://github.com/sensirion/arduino-sht)  
    - [↗Git 📂 eVOC, eNOX, SGP41](https://github.com/Sensirion/arduino-i2c-sgp41)
    - [↗Git 📂 Gas Index Algorithm for SGP41](https://github.com/Sensirion/gas-index-algorithm)
    - CO, NOx, ammonia, MiCS-6814 MEMS driver needs to be developed.
- DC PowerBrick
    - [↗Git 📂 **DRV8704**](https://github.com/uutzinger/Arduino_DRV8704)


