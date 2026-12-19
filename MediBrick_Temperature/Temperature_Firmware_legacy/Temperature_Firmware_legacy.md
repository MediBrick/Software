# MediBrick Thermistor Board Firmware

Firmware for the MediBrick 3 channel thermistor board ([Thermistor_Brick](https://github.com/MediBrick/Thermistor_Brick)).
It reads up to three thermistors, each in a Wheatstone bridge, with the microcontroller's ADC and streams the result as text over USB serial.
The instrument is configured with single line commands from a serial terminal. Settings can be stored in the microcontroller's non volatile memory.

Sketch: [Temperature_Firmware_legacy.ino](Temperature_Firmware_legacy.ino)

## Device information

### Supported boards

The sketch selects the configuration for the board you compile for.

| | ESP32 (SparkFun Thing Plus C, WROOM) | ESP32-S3 (Adafruit Feather ESP32-S3) | ESP32-C5 (SparkFun Thing Plus) |
|---|---|---|---|
| Thermistors | 3 | 2, 3 only with I2C turned off | 3 with I2C on or off |
| ADC channels | 6 | 4, 6 only with I2C turned off | 6 on ADC1 |
| Default ADC channels | 6 | 4 | 6 |
| Total ADC sampling rate (all channels together) | 20 kHz to 2 MHz | 611 Hz to 83.3 kHz | 611 Hz to 83.3 kHz |
| Bytes per conversion result in a DMA frame | 2 | 4 | 4 |
| Largest DMA frame | 4092 bytes = 2046 samples | 4092 bytes = 1023 samples | 4092 bytes = 1023 samples |
| Bits per conversion | 12 | 12 | 12 |
| USB | USB-UART bridge, the baud rate is the real line rate | native USB, the baud rate is ignored | native USB Serial/JTAG, the baud rate is ignored |

On the ESP32-S3 the third thermistor uses GPIO4, which is the I2C clock line (SCL) of the STEMMA QT connector. It can only be used when I2C is turned off (`w0`).

Each thermistor needs two ADC channels, the A and B side of its Wheatstone bridge. The firmware reports the voltage difference B-A.
ADC channel numbers are not pin numbers, the pin assignment is described in [Thermistor_Brick/assembly.md](https://github.com/MediBrick/Thermistor_Brick/blob/main/assembly.md).

**Why so few channels.** The continuous (DMA) ADC mode can only sample channels of one ADC unit, so all bridge outputs must be on ADC1.
The Adafruit Feather ESP32-S3 has only 5 free ADC1 pins, two of the ADC1 pins (GPIO3, GPIO4) are used by I2C (STEMMA QT). The ESP32-S3 also samples at most 83.3 kHz in total, the ESP32 on the Thing Plus up to 2 MHz.

Pad of the J1 header on the thermistor board and the ADC channel it is connected to:

| Pad | Function | Thing Plus C | Feather ESP32-S3 | Thing Plus ESP32-C5 |
|---|---|---|---|---|
| A5 | thermistor 1, A | A5, ADC1-CH7 | D9, ADC1-CH8 | A5, GPIO6, ADC1-CH5 |
| A4 | thermistor 1, B | A4, ADC1-CH0 | D10, ADC1-CH9 | A4, GPIO5, ADC1-CH4 |
| A3 | thermistor 2, A | A3, ADC1-CH3 | D5, ADC1-CH4 | A3, GPIO4, ADC1-CH3 |
| A2 | thermistor 2, B | A2, ADC1-CH6 | D6, ADC1-CH5 | A2, GPIO3, ADC1-CH2 |
| A1 | thermistor 3, A | GPIO6/32, ADC1-CH4 | not exposed | A1, GPIO2, ADC1-CH1 |
| A0 | thermistor 3, B | GPIO10/33, ADC1-CH5 | not exposed | A0, GPIO1, ADC1-CH0 |

On the Feather the third thermistor has to be wired by hand to A5 (GPIO8, ADC1-CH7) and the I2C clock pin SCL (GPIO4, ADC1-CH3), see above.
D11 and D12 are analog-capable on ADC2. The firmware samples the thermistor bridges on ADC1. [Adafruit Feather ESP32-S3 pinout](https://learn.adafruit.com/adafruit-esp32-s3-feather/pinouts)

On the Thing Plus ESP32-C5, Qwiic uses GPIO23 (SDA) and GPIO24 (SCL), leaving all six ADC inputs available. [SparkFun schematic](https://cdn.sparkfun.com/assets/1/9/7/4/2/SparkFun_Thing_Plus_ESP32_C5.pdf), [Espressif ADC pin assignments](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32c5/schematic-checklist.html#adc), [ESP-IDF ADC limits](https://github.com/espressif/esp-idf/blob/v5.5/components/soc/esp32c5/include/soc/soc_caps.h).


### Output

One line per output sample, values of the thermistors separated by commas. Data goes to USB serial and/or BLE serial (see `z`).
Commands are accepted on both links, the answer goes back to the link the command came from.

* Temperature mode (`m2`, default): temperature in degrees Celsius with two decimals, e.g. `36.40, 35.90, 22.10`.
  The calibration is only valid between 0 and 50 C, outside this range or if the calculation fails the value is `nan`.
* Resistance mode (`m1`): resistance of each thermistor in Ohm, calculated from the bridge voltage, supply voltage and bridge resistors, e.g. `5986, 6120, 10031`.
  Useful to check the bridge setup: with a known resistor in place of the thermistor the output should match its value.
* Voltage mode (`m0`): voltage difference of each bridge in mV, e.g. `-12, 8, 301`.

### Battery, display and button

With I2C on (`w1`) the firmware looks for a MAX17048 battery gauge and a 128x32 SSD1306 OLED (address 0x3C) on the STEMMA QT / QWIIC connector. Both are optional. With I2C off (`w0`) the firmware stops polling the gauge and updating the display. On the ESP32-S3 this also frees SCL for the third thermistor.

* Screen 1 (default): battery level, charge rate in %/hr and a charge/discharge indicator.
* Screen 2: run state, unit and the latest value of every thermistor. While measuring it refreshes twice per second, a refresh takes about 12 ms of I2C time.
* The button connects to GND. Short press switches the screen, a long press (2 s, acted on at release) puts the board into deep sleep, pressing it again wakes the board (it reboots).
  Use GPIO27 (A10) on the SparkFun Thing Plus C, GPIO12 (D12) on the Adafruit Feather ESP32-S3, or GPIO0 on the SparkFun ESP32-C5 Thing Plus. On the C5, leave the `ALRT` solder jumper open and wire the button from GPIO0 to GND. [SparkFun schematic](https://cdn.sparkfun.com/assets/1/9/7/4/2/SparkFun_Thing_Plus_ESP32_C5.pdf) · [ESP32-C5 sleep modes](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c5/api-reference/system/sleep_modes.html)
* `s` shows the battery level and charge rate.

### Limitations

The ADC runs continuously and every output sample is the average of `bin size` ADC samples ("binning"). The limits that follow from this are:

* **ADC rate.** `channels x output rate x bin size` is the total ADC sampling rate. It must be within the range of the chip (table above).
  A high output rate therefore needs a small bin size, a low output rate a large one. Averaging more samples reduces noise.
* **Frame size.** `channels x bin size` must fit in one DMA frame. This limits the bin size to 1023 / channels on the ESP32-S3 and ESP32-C5 and 2046 / channels on the ESP32.
* **Data link.** The output rate is also limited by how many bytes per second the link can carry. This depends on the line length, which is about 8 characters per thermistor plus 2.
  Conservative defaults are used for the sustainable rate of each link and can be changed (`Lu`, `Lr`):

  | Link | ESP32-S3 | ESP32 | ESP32-C5 |
  |---|---|---|---|
  | USB | 200 kBytes/s | 40 kBytes/s (80% of the UART baud rate) | 40 kBytes/s |
  | BLE | 30 kBytes/s | 25 kBytes/s | 25 kBytes/s |

  The ESP32-S3 limits are about a quarter of what was measured on a streaming test program (USB 870 kBytes/s, BLE 129 kBytes/s). The ESP32 BLE and ESP32-C5 limits are estimates.
  The limit of every enabled data output applies (`z`). If both USB and BLE are on, the lower of the two is used.
  If a link can not keep up (no client, slow connection) its buffer fills and complete lines are dropped. Dropped lines are counted per link and shown by `i`.
* **ADC accuracy.** The ESP32 ADC is not very linear. Calibration values stored in the chip are applied, and averaging reduces noise.
* Changing channels, output rate, bin size or attenuation restarts the ADC. Samples in progress are discarded.

With the factory channel and link settings the largest output rate is about 11,000 Hz on the ESP32-S3 (4 channels) and 1,500 Hz on the ESP32 and ESP32-C5 (6 channels). The minima are 1 Hz on the ESP32-S3 and ESP32-C5 and 10 Hz on the ESP32.
The program computes the exact numbers for your configuration, use `i` to see them.

## Setting up the instrument

Connect with a serial terminal at 500000 baud. Native USB on the ESP32-S3 and ESP32-C5 ignores the baud rate. Commands are lines ending with Enter. Send `?` for the command menu.
The sequence below goes from the measurements on the board to the finished configuration. Do it once for each board and store the result (step 7).

Output keeps streaming while you type. Send `<` to stop it while you configure and `>` to start it again (`.` toggles).
Messages and answers to commands are written directly to the link and can appear in the middle of a data line while streaming.
Stop the stream while you configure, or set `l5` to silence the log messages.

### 1. Bridge supply voltage

Measure the supply voltage of the bridge with a multimeter, it is about 3.3 V, and enter it in mV:

```
v3320
```

If you did not measure it, the nominal 3.3 V (`v3300`) can be used. An error here directly scales into a temperature error.

### 2. Bridge resistors

Each thermistor sits in a Wheatstone bridge with three resistors: two of nominally 20 kOhm and one of 10 kOhm.
For an accurate temperature, measure them with a multimeter at the test points on the PCB, without power.

| PCB resistor | Test points | Nominal |
|---|---|---|
| **Thermistor 1** | Jack J2 | |
| R1 | TP3 - TP4 | 10 kOhm |
| R2 | TP1 - TP3 | 20 kOhm |
| R3 | TP1 - TP2 | 20 kOhm |
| **Thermistor 2** | Jack J3 | |
| R4 | TP5 - TP6 | 20 kOhm |
| R5 | TP7 - TP8 | 10 kOhm |
| R6 | TP5 - TP7 | 20 kOhm |
| **Thermistor 3** | Jack J5 | |
| R7 | TP9 - TP10 | 20 kOhm |
| R8 | TP11 - TP12 | 10 kOhm |
| R9 | TP9 - TP11 | 20 kOhm |

R3, R4 and R7 (the resistors in series with the thermistors) matter most for the result, measure them carefully (see [assembly.md](https://github.com/MediBrick/Thermistor_Brick/blob/main/assembly.md)).
Enter the values in Ohm, one command for each thermistor (1 to 3). The example shows the nominal values, replace them with what you measured. The three values of the command `r<th>,<R1>,<R2>,<R3>` are the PCB resistors in this order (the command names are not the PCB names):

```
r1,R2,R1,R3
r2,R6,R5,R4
r3,R9,R8,R7
```

For example:

```
r1,20000,10000,20000
r2,20000,10000,20000
r3,20000,10000,20000
```

The first value is the 20k resistor from supply to the reference output, the second is the 10k resistor from the reference output to ground and the third is the 20k resistor in series with the thermistor.
If you did not measure them, use 20000, 10000, 20000.

### 3. Steinhart-Hart coefficients

The resistance of the thermistor is converted to temperature with the Steinhart-Hart equation

```
1/T = A + B ln(R) + C ln(R)^3
```

with R in Ohm and T in Kelvin. The coefficients A, B and C come from the manufacturer's temperature / resistance table in the thermistor datasheet.
They are calculated with the spreadsheet [Steinhart-Hart inverse fit.ods](https://github.com/MediBrick/Thermistor_Brick/tree/main) in the Thermistor_Brick repository:
enter the temperature and resistance pairs from the datasheet and the spreadsheet fits A, B and C.
Fit the table over the range you will measure (the calibration of this firmware is meant for 0 to 50 C).

Enter the three numbers, plain or in exponent notation:

```
h0.001111285538,0.0002371215953,7.520676806e-8
```

The same coefficients are used for all thermistors, all of them must be the same type. The values are stored with single precision (about 7 digits).

### 4. ADC attenuation

The attenuation sets the input range of the ADC. Both sides of the bridge are measured against ground, so the range must cover the voltage at both bridge nodes.

| Command | Original range | Original accurate range | ESP32-C5 effective range |
|---|---|---|---|
| `g0` | 0 to 1.1 V | 100 to 950 mV | 0 to 1000 mV |
| `g1` (default) | 0 to 1.5 V | 100 to 1250 mV | 0 to 1300 mV |
| `g2` | 0 to 2.2 V | 150 to 1750 mV | 0 to 1900 mV |
| `g3` | 0 to 3.9 V | 150 to 2450 mV | 0 to 3300 mV |

The ESP32-C5 uses per-channel calibration. [ESP32-C5 datasheet, ADC calibration results](https://documentation.espressif.com/esp32-c5_datasheet_en.pdf)

The default `g1` is chosen for body temperature measurement with a thermistor of 4.5 kOhm to 7 kOhm, a 3.3 V supply and the 20k / 10k / 20k bridge:

* thermistor node (output A) = 3.3 V x Rt / (Rt + 20 kOhm) = 0.61 V (4.5 kOhm) to 0.86 V (7 kOhm)
* reference node (output B) = 3.3 V x 10 kOhm / (10 kOhm + 20 kOhm) = 1.1 V

Both are inside the accurate range of `g1` (0.1 to 1.25 V), which also gives a finer resolution than `g3`. `g0` is not suitable, the reference node is above its accurate range.
With these resistors `g1` is accurate for thermistor resistances up to about 12 kOhm (1.25 V at the thermistor node). For colder objects (higher resistance) or other bridge resistors, check that the nodes stay inside the accurate range and use `g2` or `g3` if they do not.

### 5. Number of channels and I2C

Each thermistor uses two ADC channels: `c2` for one, `c4` for two, `c6` for three thermistors.
On the ESP32-S3, `c6` requires I2C to be turned off first (`w0`), because the third thermistor uses the I2C clock pin.

```
w0
c6
```

### 6. Output rate and bin size

Select the output rate in samples per second and thermistor, then the bin size (the number of ADC samples averaged for each output sample):

```
f50
n100
```

The total ADC rate `channels x output rate x bin size` must be inside the range of the chip. The program tells you if it is not and shows the valid ranges, For example:

```
Not changed: bin size is too large for this output rate and channel count
  Output rate 10..1538 Hz at 6 channels (USB limit: 1538 lines/s)
  Bin size    67..341 at 50 Hz output rate
```

* Changing the output rate (`f`), the channels (`c`) or the links (`u`, `l`, `b`) moves the bin size into the valid range automatically if it no longer fits. A message tells you the new bin size.
* `n` is checked strictly. A bin size that is not valid for the current output rate is refused.
* A larger bin size averages more samples and gives less noise. Select the largest bin size that your output rate allows. That means: select the output rate first, then `n` as large as accepted.

### 7. Data output

USB output is on by default. To receive the data over BLE use `zB` (BLE in addition to USB) or `zA` (USB and BLE). `zs` then switches USB off, which leaves BLE only.
The board advertises as `MediBrickThermistor` and works with any BLE serial (Nordic UART) client, e.g. the SerialUI program.
Data is only sent while a client is subscribed. Commands can be sent over BLE as well.

### 8. Check and store

Send `s` to show all settings and `i` to show the system information and the limits for the current settings. Check that the numbers are what you intended, then store them:

```
Ps
```

The stored settings are loaded when the board starts. Without `Ps` all changes are lost at reboot.

## Command reference

| Command | Description |
|---|---|
| `?` | help screen |
| `s` | show current settings |
| `i` | show system information and limits for the current settings |
| `.` | toggle start / stop |
| `>` / `<` | start / stop |
| `x` | reboot |
| `m0` / `m1` / `m2` | output voltage difference in mV / thermistor resistance in Ohm / temperature in C |
| `c2`, `c4`, `c6` | number of ADC channels (2 per thermistor) |
| `w0` / `w1` | I2C off / on (6 channels on the ESP32-S3 need I2C off) |
| `f<Hz>` | output rate per thermistor |
| `n<bin>` | ADC samples averaged per output sample |
| `g<0-3>` | ADC attenuation |
| `v<mV>` | bridge supply voltage |
| `r<th>,<R1>,<R2>,<R3>` | bridge resistors of thermistor 1 to 3 in Ohm |
| `h<A>,<B>,<C>` | Steinhart-Hart coefficients |
| `z` | toggle continuous data display on / off |
| `zs` / `zb` / `za` | switch off the data output to USB / BLE / both |
| `zS` / `zB` / `zA` | switch on the data output to USB / BLE / both (and turn the data display on) |
| `Lu<bytes/s>` | sustainable USB data rate, limits the output rate if USB output is on |
| `Lr<bytes/s>` | sustainable BLE data rate, limits the output rate if BLE output is on |
| `Lb` / `LB` | stop / start BLE now (`Ps` saves it as the boot setting; BLE is on by default) |
| `Ln<name>` | BLE name; `Ps`, then `Lb` and `LB` to apply it |
| `Lm<0-3>` | BLE mode: 0 Fast (default), 1 LowPower, 2 LongRange, 3 Balanced; BLE restarts |
| `Lt<dBm>` / `Lta` | BLE transmit power -24 to +9 dBm / default power of the mode |
| `Lbs` | status of the BLE library (printed on USB) |
| `l<0-5>` | log level: 0 debug, 1 info, 2 warning, 3 error, 4 critical, 5 none (debug messages also need `DEBUG` defined when compiling) |
| `Ps` | save settings to non volatile memory |
| `Pl` | load saved settings |
| `Pd` | print saved settings |
| `Pc` | clear saved settings, the factory defaults apply after the next reboot |
| `Pr` | load the factory defaults into the running settings now (use `Ps` to save them) |

## Factory defaults

| Setting | Default |
|---|---|
| Output | temperature (`m2`) |
| ADC channels | 6 (ESP32 and ESP32-C5), 4 (ESP32-S3) |
| I2C | on |
| Output rate | 50 Hz |
| Bin size | 168 |
| Attenuation | 1 (0 to 1.5 V) |
| Bridge supply | 3320 mV |
| Bridge resistors | nominal 20k, 10k, 20k, see `DEFAULT_R` in the sketch |
| Steinhart-Hart | A = 0.001111285538, B = 0.0002371215953, C = 7.520676806e-8 |
| Data output | USB only |
| USB limit | 200000 bytes/s (ESP32-S3), 40000 bytes/s (ESP32 and ESP32-C5) |
| BLE limit | 30000 bytes/s (ESP32-S3), 25000 bytes/s (ESP32 and ESP32-C5) |
| Log level | 1 (info) |

The defaults are in the sketch (`DEFAULT_*`, `SYS`) and are used when nothing is stored.

## Building

In Arduino IDE, select SparkFun ESP32 Thing Plus C, Adafruit Feather ESP32-S3, or SparkFun ESP32-C5 Thing Plus from the Espressif ESP32 board package. For the C5, set **USB CDC On Boot** to **Enabled** to use the USB-C connector for commands and streaming.
Libraries: AudioTools (arduino-audio-tools), NimBLE-Arduino, UUtzinger_logger, UUtzinger_BLESerial (BLE serial and `Linereader.h`) and UUtzinger_RingBuffer. They can be installed with `install_libraries.sh` / `install_libraries.ps1` in the Software folder.
