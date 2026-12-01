# MediBrick Stethoscope and Blood Pressure Firmware (v1.6)

Firmware for the ESP32-S3 Feather (Thing Plus C also supported) with the ES8388 audio codec, MPRLS pressure sensor, SSD1306 OLED, MAX17048 battery gauge, a button and Bluetooth serial.
Design decisions, the command map and the hardware test tables are in [Design.md](Design.md).

## Contents

- [Installation](#installation)
- [Features](#features)
- [Usage](#usage)
  - [Data output](#data-output)
  - [Commands](#commands)
- [Predefined settings](#predefined-settings)
  - [Configuration: Default](#configuration-default)
  - [Configuration: Stethoscope with pressure, BLE and background subtraction](#configuration-stethoscope-with-pressure-ble-and-background-subtraction)
  - [Configuration: Headphones (microphone in the ear plugs, played back to the ear plugs)](#configuration-headphones-microphone-in-the-ear-plugs-played-back-to-the-ear-plugs)
  - [Configuration: Headphones with tones and noise](#configuration-headphones-with-tones-and-noise)
  - [What the Configuration Commands do](#what-the-configuration-commands-do)
- [Sampling, Quantization, Aliasing and Noise Suppression Lab (M1 BME 330)](#sampling-quantization-aliasing-and-noise-suppression-lab-m1-bme-330)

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
- Sampling, Quantization, Aliasing and Noise Suppression Lab tools (M1 BME 330): sample rates 1, 2, 4 kHz by software decimation, alias filter on/off, 1 to 16 bit quantizer, output decimation that is heard, tones up to 100 kHz that alias, and an input noise / effective bits measurement. See "Sampling lab" below.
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
- The pressure (mmHg, one decimal) is added to the next line after a reading, at the pressure reading rate (`Qr`, 20 per second by default).
- `La<n>` sends every n-th audio frame and `Lp<n>` every n-th pressure value, to limit the data rate. Raise `La` when a link drops lines (the `i` command shows the dropped lines and kB/s per link). With `LH` `La` also decimates the audio you hear (see below). The default is `Lh`: the audio stays at the full rate and `La` only throttles the link.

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
| `Pr` / `Pr1` | Reset to factory defaults: the Default configuration (see Predefined settings) |
| `Pr2` / `Pr3` / `Pr4` | Load the configuration Stethoscope & BP / Listen to Mic / Tone Sim (see Predefined settings), save with `Ps` |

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

mmHg = (reading - zero) / Qc. The reading is low-pass filtered (first order) and arrives `Qr` times per second (20 by default).

| Command | Function |
|---|---|
| `QF` / `Qf` | Pressure low-pass on / off |
| `QF<Hz>` | Set the cutoff (0.1 Hz to 0.4 x `Qr`, 8 Hz at the default rate) and switch the low-pass on |
| `Qf<Hz>` | Set the cutoff only |
| `Qr<n>` | Readings per second, 1 to 100 (default 20, recommended 20 to 50), save with `Ps`. A cutoff above 0.4 x the new rate is lowered with a warning. `Lp<n>` then outputs `n` readings per second divided by `Lp`. |
| `Qc<x>` | Calibration factor, 0.5 to 2 |
| `Qz` | Zero now (cuff open to air) |

**Links and log**

| Command | Function |
|---|---|
| `La<n>` | Output decimation: send every n-th frame, and with `LH` play only every n-th frame (sample and hold) |
| `LH` / `Lh` | Audio output follows `La` (sample and hold) / stays at the full rate (default) and `La` thins only the data line |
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

## Predefined settings

The four configurations can be loaded with one command: `Pr1` (same as `Pr`, the factory defaults), `Pr2` (Stethoscope & BP), `Pr3` (Listen to Mic) and `Pr4` (Tone Sim). The command sets every setting, the mode, the BLE radio and the data stream, keeps only the log level, and `Ps` saves it. The blocks below do the same with explicit commands and show what each configuration sets.

Each block below is a complete configuration. Copy the whole block into the serial terminal (one command per line, USB or BLE). Every block starts with `<` (stop) and `Pr` (factory defaults) and then sets **every** setting explicitly, so the board ends up in the same known state whatever was programmed before, and it ends with `Ps` (save), so the state also survives a reboot. Type `s` afterwards and compare with the table below the block.

Notes for all presets:

- The blocks contain no comments, every line is a command. The explanation of each line is in the table after the block.
- The board receives about 250 characters while it is busy with the last slow commands (`LB`, `m3`, `Ps`). If a terminal loses characters, paste in two parts or set a delay of 50 ms per line in the terminal.
- `Pr`, `Pr1` to `Pr4` also start or stop BLE, set the mode (this starts the measurement) and switch the data stream. They do not repeat the pressure zero: send `Qz` with the cuff open to air.
- **Not saved:** data reporting (the data stream is off after every reboot, send `zS` or `zA` again) and the pressure zero (measured at every start, keep the cuff open to air when the pressure mode starts and for `Qz`).
- Several boards: give every board its own BLE name with `Ln<name>` (for example `LnSteth01`) directly before `LB`.
- Not part of the presets: `Ls<baud>` (native USB has no baud rate) and `l<0-5>` is set to 1 (info) in all blocks.

### Configuration: Default

Audio from the electret microphones (Line 1) to the headphone jack, pressure and audio running, filters and subtraction off, BLE off, data stream off (USB is the selected link).

- Audio: 16kHz, 16 bit, aliasing filter on, no input gain, no filters, no subtraction, output 80%, software gain 1, no decimation.
- Pressure: 20 readings per second, low-pass off, correction 0.9762, no decimation.
- USB output decimation 4 times.

```
<
Pr
R16
AA
Bq16
a1
o2
Gi0
Go80
Gs1
Fh20
Fh
Fl2000
Fl
N0
Ng1
Nb0
La4
Lh
Qr20
Qf4
Qf
Qc0.9762
Lp1
Tl100,3277
Tr250,3277
Tn328
Lb
Lm3
Lta
l1
zS
z
m3
Qz
Ps
```

### Configuration: Stethoscope with pressure, BLE and background subtraction

Recommended starting point for recordings with the chest piece and the background microphone: subtraction on, band-pass for heart and lung sounds, BLE and USB data, blood pressure at 50 readings per second. Heart and Lung sounds frequency range 20-2,000 Hz.

- Audio: 4 kHz, 16 bit, alias filter on, input gain 12dB, high-pass 20 Hz, low-pass 1000 Hz, subtraction on (right - left, both ears), output 80%, software gain 1.
- Audio output decimation: off.
- Data output decimation: 2, USB and BLE (2000 lines per second).
- Pressure: 50 readings per second, low-pass 5 Hz, calibration factor 0.9762, decimation should match low pass filter.
- BLE: Fast mode, power 0 dBm, name `MediBrickStethoscope`

```
<
Pr
R4
AA
Bq16
a1
o2
Gi4
Go80
Gs1
FH20
FL1000
N1
Ng1
Nb0
La2
Lh
Qr50
QF5
Qc0.9762
Lp4
Tl100,3277
Tr250,3277
Tn328
Lb
Lm0
Lt0
l1
LB
zA
m3
Qz
Ps
```

### Configuration: Headphones (microphone in the ear plugs, played back to the ear plugs)

Audio only. Microphone from ear buds to the earbuds, 32 kS/s, filters off, BLE off. USB reports one column of data.

- Audio: 32 kHz, 16 bit, alias filter on, input Line 2 (jack microphone), input gain 0 dB, no filters, no subtraction, no software gain, microphone in both ears, output 80%, 
- Audio output decimation: none.
- Data output decimation: 2, USB only, one column (16000 lines per second).
- Pressure: not running.
- BLE: off.

```
<
Pr
R32
AA
Bq16
a2
o2
Gi0
Go80
Gs1
Fh20
Fh
Fl2000
Fl
N1
Ng0
Nb0
La2
Lh
Qr20
Qf4
Qf
Qc0.9762
Lp1
Tl100,3277
Tr250,3277
Tn328
Lb
Lm3
Lta
l1
zS
m2
Ps
```

### Configuration: Headphones with tones and noise

Audio only. Simulated tones and noise (`a4`) instead of a microphone, played to the headphones. Left tone 1300 Hz and right tone 700 Hz, both amplitude 16000, white noise amplitude 8000 (added to both channels). Both tones are below half of the 8 kHz sample rate and are heard at their own pitch. Loud: lower the output with `Go<0-100>` before the headphones are on.

- Audio: 8 kHz, 16 bit, alias filter off, filters off, subtraction off, output 80%, software gain 1.
- Audio output decimation: none.
- Data output: USB only, decimation none (8000 lines per second, two columns).
- Pressure: not running.
- BLE: off.

```
<
Pr
R8
Aa
Bq16
a4
o2
Gi0
Go80
Gs1
Fh20
Fh
Fl2000
Fl
N0
Ng1
Nb0
La1
Lh
Qr20
Qf4
Qf
Qc0.9762
Lp1
Tl1300,16000
Tr700,16000
Tn8000
Lb
Lm3
Lta
l1
zS
m2
Ps
```

#### Experiments

Experiments, one command per line while listening (`s` prints a warning when a tone is above 0.45 x the sample rate):

**Sampling rate, aliasing and quantization** The table shows the left and right tone frequencies and what happens when the sample rate is lowered. The alias filter (`AA`) is on by default, which removes tones above half the sample rate. With `Aa` it is off, so tones above half the sample rate fold back into the audible range.

| Command | Left (1300 Hz) | Right (700 Hz) | What happens |
|---|---|---|---|
| `R8` | 1300 Hz | 700 Hz | Starting point, both tones below half the sample rate (4 kHz) |
| `R4` | 1300 Hz | 700 Hz | Half the sample rate is 2 kHz, no aliasing yet |
| `R2` | 700 Hz | 700 Hz | Half the sample rate is 1 kHz, the left tone folds to 2000 - 1300 = 700 Hz, both ears sound the same |
| `R1` | 300 Hz | 300 Hz | Half the sample rate is 500 Hz, left 1300 - 1000 = 300 Hz, right 1000 - 700 = 300 Hz |
| `AA` (at `R2`) | removed | 700 Hz | Alias filter on: the left tone is strongly reduced, the right tone stays |
| `Aa` | | | Alias filter off again |
| `Tn0` / `Tn8000` | | | Noise off / on |
| `Bq8`, `Bq4`, `Bq2`, `Bq1` | | | Fewer bits: the noise rises about 6 dB per bit, `Bq1` leaves only the sign of the signal. `Bq16` is off |
| `Tl7000` (at `R8`) | 1000 Hz | | A tone above half the sample rate folds back in the generator: 8000 - 7000 = 1000 Hz. `Tl1300,16000` restores it |

`R1`, `R2` and `R4` with `Aa` are the settings where the alias filter matters. 

Return to the starting point with `R8`, `Aa`, `Bq16`, `Tl1300,16000`, `Tn8000`.

**Noise cancellation experiment**

The same noise is on the left and the right channel, so subtracting left from right removes it. Audio (both ears) and USB (one column) carry the result.

1. `Tl1300,0`: the left channel is noise only, the right channel is the 700 Hz tone and noise.
2. `N1` and `Nb0`: subtraction on, offset 0.
3. `Ng0.5`: subtraction gain 0.5. Listen and observe: the noise is half as strong.
4. `Ng1`: subtraction gain 1. Listen and observe: the noise is gone, only the 700 Hz tone is left.

Back to configuration 4: `N0`, `Tl1300,16000`.

### What the Configuration Commands do

| Command | Config Default | Config Stethoscope & BP | Config Listen to Mic | Config Tone Sim | Meaning |
|---|---|---|---|---|---|
| `<` | | | | | Stop the measurement while the settings change (no clicks) |
| `Pr` | | | | | Factory defaults for all saved settings |
| `R<kHz>` | `R16` | `R4` | `R32` | `R8` | Effective sample rate. `R4` runs the codec at 8 kHz and keeps every 2nd frame. Set before the filters, because the filter range follows the rate |
| `AA` / `Aa` | `AA` | `AA` | `AA` | `Aa` | Alias filter on / off (see the lab section) |
| `Bq<1-16>` | `Bq16` | `Bq16` | `Bq16` | `Bq16` | Quantizer, 16 = off |
| `a1` / `a2` | `a1` | `a1` | `a2` | `a4` | Input: Line 1 (two electret microphones, right = stethoscope, left = background), Line 2 (jack microphone), `a3` / `a4` simulated tones / tones plus noise |
| `o1` / `o2` | `o2` | `o2` | `o2` | `o2` | Output: line out / headphone jack |
| `Gi`, `Go`, `Gs` | `Gi0`, `Go80`, `Gs1` | `Gi4`, `Go80`, `Gs1` | `Gi0`, `Go80`, `Gs1` | `Gi0`, `Go80`, `Gs1` | Hardware input gain (`Gi0` = 0 dB, `Gi4` = 12 dB, the midpoint of 0 to 8), output volume 80, software gain 1. Adjust `Gi` while watching the input level in `i` |
| `FH<Hz>` / `Fh<Hz>`, `Fh` | `Fh20`, `Fh` | `FH20` | `Fh20`, `Fh` | `Fh20`, `Fh` | High-pass: `FH20` on at 20 Hz, `Fh20` cutoff only, `Fh` off |
| `FL<Hz>` / `Fl<Hz>`, `Fl` | `Fl2000`, `Fl` | `FL1000` | `Fl2000`, `Fl` | `Fl2000`, `Fl` | Low-pass: same pattern. Config Stethoscope & BP: 1000 Hz, half of the 2000 lines per second of the data output (`R4`, `La2`); 0.4 x the rate (800 Hz) would be safer against aliasing |
| `N0` / `N1`, `Ng`, `Nb` | `N0`, `Ng1`, `Nb0` | `N1`, `Ng1`, `Nb0` | `N1`, `Ng0`, `Nb0` | `N0`, `Ng1`, `Nb0` | Subtraction R - Ng x L + Nb. Config Stethoscope & BP: result in both ears, tune `Ng` while a sound is near the background microphone only. Config Listen to Mic: `Ng0` leaves the microphone signal alone |
| `La<n>` | `La4` | `La2` | `La2` | `La1` | Data output decimation (Config Stethoscope & BP: 4 kHz / 2 = 2000 lines per second, Config Listen to Mic: 32 kHz / 2 = 16000 lines per second, Config Tone Sim: 8000 lines per second) |
| `LH` / `Lh` | `Lh` | `Lh` | `Lh` | `Lh` | The audio you hear follows `La` (sample and hold) / stays at the full rate |
| `Qr<n>` | `Qr20` | `Qr50` | `Qr20` | `Qr20` | Pressure readings per second (recommended 20 to 50) |
| `QF<Hz>`, `Qf<Hz>`, `Qf` | `Qf4`, `Qf` | `QF5` | `Qf4`, `Qf` | `Qf4`, `Qf` | Pressure low-pass: on at 5 Hz / cutoff only / off |
| `Qc<x>` | `Qc0.9762` | same | same | same | Pressure calibration factor |
| `Lp<n>` | `Lp1` | `Lp4` | `Lp1` | `Lp1` | Pressure output decimation (Config Stethoscope & BP: 50 / 4 = 12.5 values per second, 0.4 x that is the 5 Hz cutoff) |
| `Tl`, `Tr`, `Tn` | defaults | same | same | `Tl1300,16000`, `Tr700,16000`, `Tn8000` | Simulated tones and noise (only used with `a3`, `a4`) |
| `Lb`, `Lm<n>`, `Lt<dBm>`, `Lta`, `LB` | `Lb`, `Lm3`, `Lta` | `Lb`, `Lm0`, `Lt0`, `LB` | `Lb`, `Lm3`, `Lta` | `Lb`, `Lm3`, `Lta` | BLE off first, then the BLE mode and power. Config Stethoscope & BP: Fast mode with 0 dBm (the default power of Balanced), then BLE on |
| `l1` | `l1` | `l1` | `l1` | `l1` | Log level info |
| `zS`, `z`, `zA` | `zS`, `z` | `zA` | `zS` | `zS` | Data links: USB selected and data stream off in Config Default (`z` toggles it off), USB and BLE with the data stream on in Config Stethoscope & BP, USB with the data stream on in Config Listen to Mic |
| `m3` / `m2` | `m3` | `m3` | `m2` | `m2` | Mode (this also starts the measurement): both / audio only |
| `Qz` | `Qz` | `Qz` | | | Zero the pressure now (cuff open to air) |
| `Ps` | `Ps` | `Ps` | `Ps` | `Ps` | Save to flash |

What `s` must show afterwards:

| | Config Default | Config Stethoscope & BP | Config Listen to Mic | Config Tone Sim |
|---|---|---|---|---|
| Mode at boot | both | both | audio | audio |
| Input / output | Line 1 / Line 2 | Line 1 / Line 2 | Line 2 / Line 2 | tones + noise / Line 2 |
| Sample rate | 16 kHz | 4 kHz (codec 8 kHz) | 32 kHz | 8 kHz |
| Filters | off | high-pass 20 Hz, low-pass 1000 Hz on | off | off |
| Subtraction | off | on, result in both ears | on, `Ng` 0 (microphone only) | off |
| Decimation | `La4`, audio at full rate | `La2`, audio at full rate | `La2`, audio at full rate | `La1`, audio at full rate |
| Pressure | 20 per second, low-pass off | 50 per second, low-pass on at 5 Hz, `Lp4` | not used | not used |
| BLE | off | on, Fast, 0 dBm | off | off |
| Data links | USB (stream off) | USB and BLE (stream on) | USB (stream on) | USB (stream on) |

## Sampling, Quantization, Aliasing and Noise Suppression Lab (M1 BME 330)

In this lab you hear and see what the sampling rate, the number of bits, aliasing and noise subtraction do to a signal. Use the configuration **Headphones with tones and noise** (tones and noise come from the board, no microphone needed) and, for real sound, the configuration **Headphones**. Paste the configuration, then type the experiment commands one line at a time.

### Signal path

```
Input              microphone or simulated tones and noise       a1 a2 a3 a4
ADC                voltage to numbers (inside the codec, 8 to 48 kHz)
Alias filter       reduces sound above 0.4 x sampling rate       AA / Aa
Sampling rate      how many samples per second are kept           R1 ... R48
Quantizer          how many bits per sample                       Bq16 ... Bq1
High-pass, low-pass filter and gain                               FH Fh FL Fl Gs
Noise subtraction  right - Ng x left + Nb                         N0 N1 N2 Ng Nb
Output selection   line out or headphone jack                     o1 / o2
DAC                numbers back to voltage
Headphones
```

The data on USB and BLE is taken after the noise subtraction, every `La`-th sample (`La4` sends every 4th sample).

### Sampling rate and aliasing

- The highest frequency a sampled signal can hold is half the sampling rate: 4 kHz at `R8`, 1 kHz at `R2`, 500 Hz at `R1`. `s` shows the current rate.
- A tone above half the sampling rate **aliases**: it is heard at a lower, wrong frequency. For a tone between half and one times the sampling rate the heard frequency is sampling rate - tone. Example: 1300 Hz at `R2` (2 kHz) is heard at 2000 - 1300 = 700 Hz.
- The alias filter `AA` strongly reduces the sound above 0.4 x the sampling rate before it is sampled, so there is (almost) no aliasing. `Aa` turns it off, so you can hear it.
- Where you can hear aliasing:

| Situation | Aliasing |
|---|---|
| Simulated tone (`a3`, `a4`) above half the sampling rate, with `Aa` | yes, at every rate |
| Microphone at `R1`, `R2`, `R4`, with `Aa` | yes |
| Microphone at `R8` or higher | no, the codec has its own filter (`Aa` has no effect, a warning says so) |
| `La` larger than 1 with `LH` and the low-pass off | yes, the headphone signal is thinned like the data. Low-pass `FL` below 0.4 x rate / `La` removes it |

### Quantization

- `Bq16` is full resolution (16 bit), `Bq8` keeps 8 bits, `Bq1` keeps only the sign of the signal (a square wave).
- Every bit removed adds about 6 dB of noise: the sound gets rough, then hissing, then like a buzzer.

### Noise suppression

- The right channel is the stethoscope microphone and the left channel the background microphone. `N1` plays right - `Ng` x left in both ears (`N2`: left original, right result). `Ng` is the gain on the background, `Nb` an offset, `N0` is off.
- Noise that reaches both microphones equally is removed with `Ng1`. The experiment is under Configuration: Headphones with tones and noise.
- `i` shows the noise of a microphone input and the effective number of bits (`n/a` for simulated input). Quantizing to more bits than that changes nothing you can hear.

### Exercises

1. Configuration **Headphones with tones and noise**, then `R4`, `R2`, `R1` with `Aa`: write down what you hear and compare with 2000 - 1300 and 1000 - 700.
2. At `R2` type `AA`, then `Aa`: what happens to the left tone?
3. `Bq8`, `Bq4`, `Bq2`, `Bq1`, `Bq16`: when does the 700 Hz tone stop sounding like a tone?
4. Noise cancellation experiment: why is the noise gone at `Ng1` and only half as strong at `Ng0.5`?
5. Configuration **Headphones** with the microphone: `i` for the noise and effective bits, then `R2` with `Aa` and speak. Is there aliasing? Try `R8` and compare.

Not provided: 24 and 32 bit audio (the analog front end limits the useful resolution to about 12 to 15 bits). Test procedures: [Design.md](Design.md), "Test / validation (Nov 23 update)" (T-U1 to T-U5).
