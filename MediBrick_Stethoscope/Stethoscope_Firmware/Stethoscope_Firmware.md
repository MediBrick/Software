# MediBrick Stethoscope and Blood Pressure Firmware (v1.5)

Firmware for the ESP32-S3 Feather (Thing Plus C also supported) with the ES8388 audio codec, MPRLS pressure sensor, SSD1306 OLED, MAX17048 battery gauge, a button and Bluetooth serial.
Design decisions, the command map and the hardware test tables are in [Design.md](Design.md).

## Installation

Open `Stethoscope_Firmware/Stethoscope_Firmware.ino` in the Arduino IDE (or use `arduino-cli`) and flash it to the ESP32-S3.

The libraries can be installed with the scripts in the top folder of this repository ([Unix Shell](/install_libraries.sh), [Windows Power Shell](/install_libraries.ps1)). They install:

- [Adafruit BusIO](https://github.com/adafruit/Adafruit_BusIO)
- [Adafruit GFX Library](https://github.com/adafruit/Adafruit-GFX-Library)
- [SparkFun MAX1704x](https://github.com/sparkfun/SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library)
- [Adafruit SSD1306](https://github.com/adafruit/Adafruit_SSD1306)
- [arduino-audio-driver](https://github.com/pschatzmann/arduino-audio-driver) (pschatzmann, ES8388 codec driver)
- [UUtzinger BLESerial](https://github.com/uutzinger/Arduino_BLESerial), [MPR](https://github.com/uutzinger/Arduino_MPR) (pressure sensor driver), [RingBuffer](https://github.com/uutzinger/Arduino_RingBuffer) and [logger](https://github.com/uutzinger/logger)

The audio is handled with the ESP-IDF `i2s_std` driver, `arduino-audio-tools` is not needed.

Board: Adafruit Feather ESP32-S3 (`esp32:esp32:adafruit_feather_esp32s3`) or SparkFun Thing Plus C (`esp32:esp32:esp32thing_plus_c`). Check that the pin map at the top of the sketch matches your wiring.
Recommended board options: "USB Mode: Hardware CDC and JTAG" and "USB CDC On Boot: Enabled". With this setting the firmware can tell whether a USB host is plugged in, which the low battery shutdown uses.

Compile check:

```sh
arduino-cli compile --fqbn esp32:esp32:adafruit_feather_esp32s3 Stethoscope_Firmware
```

## Features

- Stethoscope audio from the electret microphones (Line 1), a jack microphone (Line 2), or simulated tones and noise, to the line out or the headphone jack.
- Blood pressure readings in mmHg, shown on the OLED.
- Audio data (left, right) and pressure over USB serial and/or Bluetooth serial as text lines.
- Audio chain on core 1: high-pass and low-pass filter, software gain, optional subtraction of a background microphone (R - g*L), selectable sample rate (1 to 48 kHz), alias filter, bit depth quantizer, decimation of the output, click-free start/stop with fades.
- Sampling lab tools (BME 330 lab M1): sample rates 1, 2, 4 kHz by software decimation, alias filter on/off, 1 to 16 bit quantizer, output decimation that is heard, tones up to 100 kHz that alias, and an input noise / effective bits measurement. See "Sampling lab" below.
- Settings are saved to flash (NVS) and restored at boot.
- Button: short press switches the OLED screen, long press (2 s, then release) goes to deep sleep, a press wakes up. The button connects the pin to GND.
- Auto shutoff after 4.5 hours.
- Low battery warning below 10 %. Shutdown (deep sleep) at 5 % or 3.4 V or less, for 20 s, when no USB host is plugged in and the battery is not charging.
- Bluetooth stall watchdog: if the BLE sender is stuck (subscribed, buffer at least half full, nothing sent for 5 s) BLE restarts and the client has to connect again.

## Usage

Connect the MediBrick to a computer over USB, open a serial terminal (Serial Monitor of the Arduino IDE, or any terminal; 500000 baud applies to UART boards only, native USB ignores the baud rate) and type `?` for the help screen. Commands are lines: type the command and press Enter. Commands also work over Bluetooth, and the answer goes back on the link the command came from.

By default the board runs in mode 3 (audio and pressure). The pressure is zeroed when the pressure mode starts, so keep the cuff open to air at that moment.  Turn data reporting on and off with `z`; the `s` command shows the current state of all settings.

### Data output

Text lines, one per output sample, each ending with a single newline. Each signal keeps its column within a mode; a line may have fewer numbers than another (the receiving program must accept that).

| Mode | Audio only | With a new pressure reading | Pressure only (`m1`) |
|---|---|---|---|
| `N0` | `left,right` | `left,right,pressure` | `pressure` |
| `N1` | `result` | `result,pressure` | `pressure` |
| `N2` | `left,right` | `left,right,pressure` | `pressure` |

- `left` and `right` are the filtered channels. With `N1` only the subtracted result is sent (`R - Ng*L + Nb`, clipped to 16 bit, what both ears hear), which halves the data rate. With `N2` `left` is the filtered background (not subtracted) and `right` is the result.
- The pressure (mmHg, one decimal) is added to the next line after a reading, about 10 times per second.
- `La<n>` sends every n-th audio frame and `Lp<n>` every n-th pressure value, to limit the data rate. Raise `La` when a link drops lines (the `i` command shows the dropped lines and kB/s per link). With `LH` (default) `La` also decimates the audio you hear (see below), use `Lh` if you only want to throttle the link.

### Commands

Numbers are typed directly behind the command letters, for example `Fh200`, `Gs2`, `R16`.

**General**

| Command | Function |
|---|---|
| `?` | Help screen |
| `s` | Show current settings |
| `i` | Show system info and limits (versions, heap, audio timing, link rates and dropped lines, battery, quantizer, input noise and effective bits since the last `i`) |
| `x` | Reboot |

**Data and start/stop**

| Command | Function |
|---|---|
| `z` | Toggle data reporting on/off |
| `zs` / `zb` / `za` | Data reporting off on USB / BLE / both |
| `zS` / `zB` / `zA` | Data reporting on on USB / BLE / both |
| `.` | Toggle start/stop of the measurement |
| `>` / `<` | Start / stop the measurement |
| `A0` / `A1` | Autostart at boot off / on |

**Mode**

| Command | Function |
|---|---|
| `m0` | Audio and pressure off (battery, display, button and commands stay on) |
| `m1` | Pressure only |
| `m2` | Audio only |
| `m3` | Both |

**Persistence**

| Command | Function |
|---|---|
| `Ps` | Save settings to flash |
| `Pl` | Load settings from flash |
| `Pd` | Print the saved settings |
| `Pc` | Clear the saved settings |
| `Pr` | Reset to factory defaults |

**Input and output line**

| Command | Function |
|---|---|
| `a1` | Input Line 1 (electret microphones with amplifier) |
| `a2` | Input Line 2 (jack microphone) |
| `a3` | Simulated tones, left and right |
| `a4` | Simulated tones plus white noise |
| `o1` | Output Line 1 (line out) |
| `o2` | Output Line 2 (headphone) |

**Filter, gain and sample rate** (engineering)

| Command | Function |
|---|---|
| `FH<Hz>` | High-pass on, set cutoff |
| `Fh` / `Fh<Hz>` | High-pass off / set cutoff only |
| `Fh+` / `Fh-` | Step the high-pass cutoff |
| `FL<Hz>` | Low-pass on, set cutoff |
| `Fl` / `Fl<Hz>` | Low-pass off / set cutoff only |
| `Fl+` / `Fl-` | Step the low-pass cutoff |
| `Gi<0-8>`, `Gi+`, `Gi-` | Hardware input gain (3 dB steps) |
| `Go<0-100>`, `Go+`, `Go-` | Hardware output (headphone/line) volume |
| `Gs<x>`, `Gs+`, `Gs-` | Software gain |
| `R<1\|2\|4\|8\|16\|32\|48>` | Effective sample rate in kHz (filters follow). R1, R2, R4 run the codec at 8 kHz and keep every 8th, 4th, 2nd frame |
| `AA` / `Aa` | Alias filter on (default) / off. 4th order low-pass at 0.4 x sample rate before the frames are dropped; applies to simulated input at every rate and to the microphone only at R1, R2, R4. At 8 kHz and higher the codec filter of a microphone input can not be turned off |
| `Bq<1-16>` | Quantizer: reduce the resolution to 1 to 16 bits (16 = off), after the decimation, before filters and gain. `Bq1` gives a sign signal (+-16384) |

**Background subtraction** (engineering)

Result = R - Ng*L + Nb, with L the background microphone (left) and R the stethoscope microphone (right).

| Command | Function |
|---|---|
| `N0` | Subtraction off |
| `N1` | Result in both ears |
| `N2` | Left original (filtered), result in the right ear |
| `Ng<x>` | Gain on the left (background) channel |
| `Nb<x>` | Bias in counts (acts with `N1` and `N2`) |

**Simulation** (inputs `a3` and `a4`)

| Command | Function |
|---|---|
| `Tl<Hz>[,<amp>]` | Left tone, 1 Hz to 100 kHz (above 0.45 x sample rate it aliases with `Aa` or is removed with `AA`; a warning is printed) |
| `Tr<Hz>[,<amp>]` | Right tone, same range |
| `Tn<amp>` | White noise on both channels, amplitude 0 to 32767 counts |

**Pressure** (engineering)

mmHg = (reading - zero) / Qc. The reading is low-pass filtered (first order) and arrives 10 times per second.

| Command | Function |
|---|---|
| `QF` / `Qf` | Pressure low-pass on / off |
| `QF<Hz>` | Set the cutoff (0.1 to 4 Hz) and switch the low-pass on |
| `Qf<Hz>` | Set the cutoff only |
| `Qc<x>` | Calibration factor, 0.5 to 2 |
| `Qz` | Zero now (cuff open to air) |

**Links and log**

| Command | Function |
|---|---|
| `La<n>` | Output decimation: send every n-th frame, and with `LH` play only every n-th frame (sample and hold) |
| `LH` / `Lh` | Audio output follows `La` (default) / stays at the full rate and `La` thins only the data line |
| `Lp<n>` | Pressure output decimation |
| `l<0-5>` | Log level: 0 debug ... 5 none |
| `Ls<baud>` | Baud rate (UART boards only) |

**Bluetooth serial** (off by default in this firmware)

| Command | Function |
|---|---|
| `Lb` / `LB` | Stop / start BLE now. `Ps` saves it as the boot setting |
| `Ln<name>` | BLE name; `Ps`, then `Lb` and `LB` to apply |
| `Lm0` | Fast: 7.5 ms link, +9 dBm |
| `Lm1` | LowPower: 60-120 ms, -6 dBm |
| `Lm2` | LongRange: coded PHY, +9 dBm |
| `Lm3` | Balanced: 15-30 ms, 0 dBm (default) |
| `Lt<dBm>` | BLE transmit power, -24 to +9 dBm |
| `Lta` | Default power of the BLE mode |
| `Lbs` | Status of the BLE library (printed on USB) |

Notes:

- The BLE radio bursts can be heard or seen in the microphone signal. Record audio with BLE off (`Lb`).
- The mode restarts BLE, so the Bluetooth client has to connect again.
- Rough BLE limits: In the hardware tests Balanced carried about 10 kB/s and Fast up to about 90 kB/s. Use `La` to stay below the limit.

## Sampling lab (BME 330 lab M1)

The processing runs in this order. The codec/I2S rate `hw` is 8, 16, 32 or 48 kHz (at least 8 kHz); the effective rate `fs` is what `R` sets.

```
codec (hw) -> [simulation] -> alias filter AA -> keep every D-th frame (D = hw/fs) -> quantizer Bq
           -> high-pass, gain, low-pass -> subtraction -> data line (every La-th) -> clip -> hold D times -> DAC (hw)
```

- **Aliasing.** The codec filters the microphone at about 0.45 x its own rate, so at 8 kHz and above a real signal above fs/2 is removed, not aliased, and `Aa` has no effect on a microphone there (a warning says so). To see aliasing use `R1`, `R2` or `R4` with `Aa`, a simulated tone above fs/2, or a higher rate with `La` decimation without low-pass. Example: `a3`, `R8`, `Aa`, `Tl7000` sounds at 1000 Hz; with `AA` it is removed. Tones above hw/2 (4 kHz at R1 to R4) alias inside the generator before any filter.
- **Resolution.** `Bq<n>` keeps n bits (step 2^(16-n) counts). `Bq1` gives a square wave with the zero crossings of the signal. The noise floor rises about 6 dB per bit removed.
- **Output decimation.** `La<n>` with `LH` keeps every n-th frame of the processed signal and holds it, so what you hear is the data stream. `La` thins after the processing (output rate), `R` before it (models the converter rate and lowers the CPU load). The low-pass `FL` is the anti-alias filter for `La`. On BLE the `La16` that avoids dropped lines reduces the audio to 1 kHz with `LH`; use `Lh` to throttle only the link.
- **Noise and effective bits.** `i` prints, for a microphone input, the mean (DC offset), the noise in counts rms and dBFS, and the effective bits = log2(65536 / (noise x sqrt(12))), measured at the codec rate over the time since the last `i`. With a quiet input this is the noise floor of the whole input chain (microphone, amplifier, codec). It is `n/a` for simulated input, with fewer than 1000 samples, or when the input clipped. A quantizer at or above the effective bits changes nothing audible; compare with `Gi` (analog gain).
- Not provided: 24 and 32 bit audio (the analog front end limits the useful resolution to about 12 to 15 bits).
- Test procedures: [Design.md](Design.md), "Test / validation (Nov 23 update)" (T-U1 to T-U5).
