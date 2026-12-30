# MediBrick Stethoscope and Blood Pressure Firmware (v1.7)

Firmware for the ESP32-S3 Feather (Thing Plus C also supported) with the ES8388 audio codec, MPRLS pressure sensor, SSD1306 OLED, MAX17048 battery gauge, a button and Bluetooth serial.
Design decisions, the command map and the hardware test tables are in [Design.md](Design.md).

Version v1.7 adopts the shared Status and Battery layouts, adds a dedicated large cuff-pressure page, and sends changed OLED regions in bounded transfers.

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
- [Arduino Audio Driver fork](https://github.com/uutzinger/Arduino_AudioDriver/tree/fix/es8388-standby) (`fix/es8388-standby`, ES8388 codec shutdown fix used by both MediBrick installers)
- [UUtzinger BLESerial](https://github.com/uutzinger/Arduino_BLESerial), [MPR](https://github.com/uutzinger/Arduino_MPR) (pressure sensor driver), [RingBuffer](https://github.com/uutzinger/Arduino_RingBuffer) and [logger](https://github.com/uutzinger/logger)

The audio is handled with the ESP-IDF `i2s_std` driver, `arduino-audio-tools` is not needed.

The bench board was the Adafruit Feather ESP32-S3 8 MB without PSRAM (`esp32:esp32:adafruit_feather_esp32s3_nopsram`). The other Feather ESP32-S3 option (`esp32:esp32:adafruit_feather_esp32s3`) and SparkFun Thing Plus C (`esp32:esp32:esp32thing_plus_c`) also have compile checks. Check the pin map at the top of the sketch against your wiring.

The bench used Hardware CDC and JTAG with USB CDC on boot enabled and the Default 8 MB partition scheme (3 MB app, 1.5 MB SPIFFS). Native USB provides host and transport status. Low-battery handling uses the separate VBUS sense input when configured. [Bench results and deferred checks](TaskList.md#proposed-bench-procedures-and-pass-criteria)

Compile check:

```sh
arduino-cli compile --fqbn 'esp32:esp32:adafruit_feather_esp32s3_nopsram:USBMode=hwcdc,CDCOnBoot=cdc,UploadMode=default,PartitionScheme=default_8MB' Stethoscope_Firmware
```

## Features

- Stethoscope audio from the electret microphones (Line 1), a jack microphone (Line 2), or simulated tones and noise, to the line out or the headphone jack.
- Blood pressure readings in mmHg, shown on the OLED.
- Audio data (left, right) and pressure over USB serial and/or Bluetooth serial as text lines.
- Audio chain on core 1: high-pass and low-pass filter, software gain, optional subtraction of a background microphone (R - g*L), selectable sample rate (1 to 48 kHz), alias filter, bit depth quantizer, decimation of the output, click-free start/stop with fades.
- Sampling, Quantization, Aliasing and Noise Suppression Lab tools (M1 BME 330): sample rates 1, 2, 4 kHz by software decimation, alias filter on/off, 1 to 16 bit quantizer, output decimation that is heard, tones up to 100 kHz that alias, and an input noise / effective bits measurement. See "Sampling lab" below.
- Settings are saved to flash (NVS) and restored at boot.
- Button: short press switches the OLED screen, long press (2 s, then release) goes to deep sleep, a press wakes up. The button connects the pin to GND.
- Auto shutoff after 4.5 hours. Button sleep and automatic sleep give USB and BLE a bounded drain window, then close the peer and stop acquisition before deep sleep. A failed manual sleep restores the run state.
- Before deep sleep, the firmware transmits the OLED display-off and charge-pump-off commands, then releases the I²C pins. On the Feather ESP32-S3 it switches off the NeoPixel rail and switches off STEMMA QT once SDA and SCL are isolated. Wake restores STEMMA QT power before initializing I²C. [Board current and rail verification](TaskList.md#bench-current)
- Low-charge warning below 10%. The voltage policy requests deep sleep after 20 seconds at or below **3.30 V**. After low-battery shutdown, **3.50 V** is required to start acquisition or BLE again on battery. A failed gauge reading leaves the low-battery wake lock in place.
- The default build has no VBUS sense input. On the stock Feather, charge over USB and then press D12 to wake. A board with a verified active-high logic-level VBUS sense input can set `STETHOSCOPE_VBUS_SENSE_PIN` in its build. [Feather power and charging](https://learn.adafruit.com/adafruit-esp32-s3-feather/power-management)
- Bluetooth session recovery clears pending commands, replies, and telemetry after disconnect or unsubscribe. If notifications from the ended subscription may still be queued in the controller, the firmware closes that peer before allowing fresh output. The stall watchdog also closes the peer if output remains queued for five seconds without notification progress. The BLE host stays active, and USB and acquisition continue. Use `Lbs` or `i` to check peer state, stall disconnects, and the last recovery error.

## Usage

Connect the MediBrick to a computer over USB, open a serial terminal (Serial Monitor of the Arduino IDE, or any terminal; 500000 baud applies to UART boards only, native USB ignores the baud rate) and type `?` for the help screen. Commands are lines: type the command and press Enter. Commands also work over Bluetooth, and the answer goes back on the link the command came from.

By default the board runs in mode 3 (audio and pressure). The pressure is zeroed when the pressure mode starts, so keep the cuff open to air at that moment.  Turn data reporting on and off with `z`; the `s` command shows the current state of all settings.

The firmware checks the gauge before starting acquisition or BLE. There is no default serial-monitor pause. A bench build can set `STETHOSCOPE_BOOT_PAUSE_MS` to delay peripheral initialization after the battery check. If the OLED is unavailable at boot, the firmware continues and retries it every five seconds. Use `i` to review the boot and live peripheral results.

The OLED starts on Status at cold boot and on wake. Status shows the mode and run state, battery, USB and BLE readiness, and audio and cuff-pressure health. In Pressure or Both mode, the next button tap opens Cuff Pressure with large digits when the reading is fresh. The next page is Battery, with charge percentage, voltage, signed rate, and a low-battery warning. In Audio and Off modes, Status advances directly to Battery.

The OLED skips unchanged regions and sends at most one address command or 12-byte data burst per foreground pass, with a 3 ms timeout per transfer. Use `i` to inspect successfully sent OLED frame I²C bytes, transfer timing, and the last recorded failure.

`Li` selects 100 kHz, the default for factory presets and older saved settings. `LI` selects 400 kHz. Both commands apply immediately to the shared bus. Use `Ps` to save the speed for `Pl` and the next boot. Use `i` to see the controller clock and selected speed.

`Lir` restarts the shared I²C controller at the selected speed and checks the MPRLS, ES8388, MAX17048, and OLED. The MPRLS driver uses the same restart path during automatic recovery. Recovery retains the pressure zero and calibration, checks the codec route and mute state, and restores the OLED at its requested power and contrast. If the codec fails verification and cannot be restored, audio stops and an active pressure channel continues. Use `i` to review the last recovery result and the SDA/SCL levels sampled with the controller released.

If the MAX17048 is missing at startup or an I²C read fails during operation, the firmware retries the gauge every five seconds. It waits for a fresh conversion after recovery and then publishes a complete voltage, charge percentage, and charge-rate sample. Use `i` to check recovery state and the last failed register operation. A missing or stale sample cannot clear the low-battery wake lock.

### Data output

Text lines, one per output sample, each ending with a single newline. Each signal keeps its column within a mode; a line may have fewer numbers than another (the receiving program must accept that).

Continuous telemetry uses header-free numeric rows on USB and BLE, including at stream start, reconnect, and after layout changes. Send `H` to see the current field header on the issuing link, even when acquisition or telemetry is stopped. For example, with `m3` and `N1`, `H` returns `[#] STETHOSCOPE_FIELDS,result_counts,pressure_mmHg(optional)`. The one-shot `Q` command returns its labeled reading or a status message.

| Mode | Audio only | With a new pressure reading | Pressure only (`m1`) |
|---|---|---|---|
| `N0` | `left,right` | `left,right,pressure` | `pressure` |
| `N1` | `result` | `result,pressure` | `pressure` |
| `N2` | `left,right` | `left,right,pressure` | `pressure` |

- `left` and `right` are the filtered channels. With `N1` only the subtracted result is sent (`R - Ng*L + Nb`, clipped to 16 bit, what both ears hear), which halves the data rate. With `N2` `left` is the filtered background (not subtracted) and `right` is the result.
- Pressure is reported in mmHg with one decimal. In mixed mode each link adds a new pressure value to its next eligible audio row. The trailing field is omitted when no new value is available, or when the value is older than one second or two pressure sample intervals, whichever is longer.
- `Lsa<n>` and `Lba<n>` send every n-th eligible record on USB and BLE independently. In `m1` the link factor is applied after the pressure factor `Lp<n>`. In `m3` each link attaches the latest eligible pressure value to its next audio row. If several pressure values arrive before that row, the newest is used. Headphone playback has its own factor.

### Commands

Numbers are typed directly behind the command letters, for example `Fh200`, `Gs2`, `R16`.

`?` prints the versioned, bordered help menu on the link that issued the command. `i` shows the boot report, current system status, and diagnostic counters. `s` shows live settings and run state, and `Pd` shows the saved profile if one exists. The settings reports include copyable configuration commands and identify settings that take effect at boot or at the next BLE start.

Every line of an explicit query or required workflow prompt starts with `[#] ` and is available even at `l5`. Action confirmations and diagnostics use severity labels. For example, `l2` hides successful setting changes, and `l3` still shows rejected settings as `[ERROR]`. Command replies are queued on the issuing link even when telemetry is off. Background firmware diagnostics go to USB.

**General**

| Command | Function |
|---|---|
| `?` | Help screen |
| `s` | Show current settings |
| `i` | Show the boot report, system status and limits, including audio timing, link rates, dropped lines, battery and input noise |
| `l` / `l<0–5>` | Show or set the log level. `0` debug, `1` info, `2` warning, `3` error, `4` critical, `5` none |
| `x` | Reboot |

**Data and start/stop**

| Command | Function |
|---|---|
| `z` | Toggle data reporting on/off |
| `H` | Show the configured data field header on the issuing link |
| `zs` / `zb` / `za` | Data reporting off on USB / BLE / both |
| `zS` / `zB` / `zA` | Data reporting on on USB / BLE / both |
| `.` | Toggle start/stop of the measurement |
| `>` / `<` | Start / stop the measurement |
| `A` / `A0` / `A1` | Show, disable, or enable acquisition autostart at boot |

**Mode**

| Command | Function |
|---|---|
| `m` | Show selected and active measurement modes |
| `m0` | Audio and pressure off (battery, display, button and commands stay on) |
| `m1` | Pressure only |
| `m2` | Audio only |
| `m3` | Both |

**Persistence**

| Command | Function |
|---|---|
| `Ps` | Save and verify a complete versioned profile before selecting it. |
| `Pl` | Apply the saved mode, settings, and live BLE configuration. Keep the current acquisition state when the saved mode permits it. |
| `Pd` | Print the saved settings or report a missing, invalid, or unsupported profile. |
| `Pc` | Clear the saved settings |
| `Pr` / `Pr1` | Reset to factory defaults: the Default configuration (see Predefined settings) |
| `Pr2` / `Pr3` / `Pr4` | Load the configuration Stethoscope & BP / Listen to Mic / Tone Sim (see Predefined settings), save with `Ps` |

`Ps` writes and verifies the inactive profile slot before selecting it. The previously selected profile stays available if the save is interrupted before selection. Older key-based profiles load directly and are converted on the next successful save.

At boot and on `Pl`, a failed device configuration is retried with defaults for that device. Settings that other devices accepted still apply. Use `i` to see the failed operation and whether the device is using defaults or is unavailable. When saved BLE settings differ from the live radio, `Pl` queues its reply before the radio transition. An unchanged radio keeps its connection.

Individual setting commands and preset changes retain the previous measurement configuration when a hardware change fails. A failed audio reconfiguration attempts to restore the previous clock, routing, and run state. If audio cannot be restored, the firmware reports incomplete recovery and keeps any previously active pressure acquisition running.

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

For steady background picked up by both microphones, start with `Ng1`, `Nb0`, and `N2` to compare the left channel with the result. Use `N1` to listen to the result in both ears. Increasing hardware input gain also raises input noise. `Gi8` applies +24 dB, so use `i` to check the peaks and clipping before leaving the gain there.

If a wake produces a sudden burst of louder static or crackling that persists during playback, take the earbuds out and use D12 to sleep and wake again. A later wake often restores the lower background. Intermittent noise of this kind remained audible during the subtraction bench checks. [Stethoscope wake and audio bench notes](TaskList.md#bench-wake)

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
| `Q` / `Qs` | Show the latest fresh pressure reading or the pressure settings and run state |
| `QF` / `Qf` | Pressure low-pass on / off |
| `QF<Hz>` | Set the cutoff (0.1 Hz to 0.4 x `Qr`, 8 Hz at the default rate) and switch the low-pass on |
| `Qf<Hz>` | Set the cutoff only |
| `Qr<n>` | Readings per second, 1 to 100 (default 20, recommended 20 to 50). Save with `Ps`. A cutoff above 0.4 x the new rate is lowered with a warning. `Qr` divided by `Lp` gives the nominal rate of pressure values available to the links. |
| `Qc<x>` | Calibration factor, 0.5 to 2 |
| `Qz` | Zero now (cuff open to air) |

**OLED, links, and log**

| Command | Function |
|---|---|
| `O` / `o` | Turn the OLED and its charge pump on / off for this session. Battery-gauge polling continues. `o1` and `o2` select the audio output. |
| `Oc` / `Oc<0-255>` | Show or select OLED contrast. Save with `Ps`. A setting made while the OLED is off applies when it is turned on. |
| `Li` / `LI` | Select 100 kHz (default) or 400 kHz on the shared I²C bus. Save with `Ps`. |
| `Lir` | Restart the shared I²C controller at the selected speed and check the peripherals. The reply goes to the issuing link. |
| `Lsa` / `Lsa<n>`, `Lba` / `Lba<n>` | Show or set the USB and BLE telemetry factors independently from 1 to 255. Save with `Ps`. |
| `Lsu` / `Lsu<bytes/s>`, `Lbu` / `Lbu<bytes/s>` | Show or set the estimated usable payload rate from 500 to 4,000,000 bytes/s. These estimates do not throttle either link. |
| `LH` / `LH<n>`, `Lh` | Enable playback sample-and-hold with the stored factor or set its factor from 1 to 255. `Lh` restores full-rate playback. Save with `Ps`. |
| `Lp<n>` | Select every n-th pressure reading before per-link telemetry selection. |
| `l` / `l<0-5>` | Show or set log level from 0 (debug) to 5 (none) |
| `Ls<baud>` | Baud rate (UART boards only) |
| `Lss` / `Lsr` | USB link readiness, queue depth, drops and resets, or nominal audio and pressure output rates |

With hardware USB Serial/JTAG CDC, an attached host can stop polling when its read buffer fills. The firmware retains pending USB output in that state and drops whole new telemetry records when the queue fills. When the host resumes, the queued record suffix is sent before new output. `Lss`, including when issued over BLE, shows whether the bus is present, whether the transport is ready, and how many times a detach cleared the queue.

**Bluetooth serial** (off by default in this firmware)

| Command | Function |
|---|---|
| `Lb` / `LB` | Stop / start BLE now. `Ps` saves it as the boot setting |
| `Lbn<name>` | Advertised name at the next radio start. Longer printable names are shortened to 21 characters. Save with `Ps`. |
| `Lbm0` | Fast: 7.5 ms link, +9 dBm |
| `Lbm1` | LowPower: 60-120 ms, -6 dBm |
| `Lbm2` | LongRange: coded PHY, +9 dBm |
| `Lbm3` | Balanced: 15-30 ms, 0 dBm (default) |
| `Lbp<dBm>` | BLE transmit power, -24 to +9 dBm |
| `Lbpd` | Restore the default power of the BLE mode. Restarts BLE if running. |
| `Lbs` / `Lbr` | BLE link and library status or nominal audio and pressure output rates, returned on the issuing link |

Notes:

- The BLE radio bursts can be heard or seen in the microphone signal. Record audio with BLE off (`Lb`).
- Selecting a different active mode restarts BLE. Selecting the current mode keeps the connection.
- Rough BLE limits: In the hardware tests Balanced carried about 10 kB/s and Fast up to about 90 kB/s. Use `Lba` to stay below the limit.

An older profile with one shared decimation factor uses that factor for USB, BLE, and the saved playback factor on first load. The previous `LH` / `Lh` state is preserved. For terminal scripts, replace `La<n>` with `Lsa<n>` and `Lba<n>` to set both links. If the script also used `LH` to make playback follow that factor, send `LH<n>` explicitly.

Update older terminal scripts using this mapping. The previous spellings have been retired.

| Previous spelling | Current spelling |
|---|---|
| `Ln<name>` | `Lbn<name>` |
| `Lm<0-3>` | `Lbm<0-3>` |
| `Lt<dBm>` | `Lbp<dBm>` |
| `Lta` | `Lbpd` |

## Predefined settings

The four configurations can be loaded with one command: `Pr1` (same as `Pr`, the factory defaults), `Pr2` (Stethoscope & BP), `Pr3` (Listen to Mic) and `Pr4` (Tone Sim). The command sets every setting, the mode, the BLE radio and the data stream, keeps only the log level, and `Ps` saves it. The blocks below do the same with explicit commands and show what each configuration sets.

Each block below is a complete configuration. Copy the whole block into the serial terminal (one command per line, USB or BLE). Every block starts with `<` (stop) and `Pr` (factory defaults) and then sets **every** setting explicitly, so the board ends up in the same known state whatever was programmed before, and it ends with `Ps` (save), so the state also survives a reboot. Type `s` afterwards and compare with the table below the block.

Notes for all presets:

- The blocks contain no comments, every line is a command. The explanation of each line is in the table after the block.
- The board receives about 250 characters while it is busy with the last slow commands (`LB`, `m3`, `Ps`). If a terminal loses characters, paste in two parts or set a delay of 50 ms per line in the terminal.
- `Pr`, `Pr1` to `Pr4` also start or stop BLE, set the mode (this starts the measurement) and switch the data stream. They do not repeat the pressure zero: send `Qz` with the cuff open to air.
- **Not saved:** data reporting (the data stream is off after every reboot, send `zS` or `zA` again) and the pressure zero (measured at every start, keep the cuff open to air when the pressure mode starts and for `Qz`).
- Several boards: give every board its own BLE name with `Lbn<name>` (for example `LbnSteth01`) directly before `LB`.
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
Lsa4
Lba4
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
Lbm3
Lbpd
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
Lsa2
Lba2
Lh
Qr50
QF5
Qc0.9762
Lp4
Tl100,3277
Tr250,3277
Tn328
Lb
Lbm0
Lbp0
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
Lsa2
Lba2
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
Lbm3
Lbpd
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
Lsa1
Lba1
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
Lbm3
Lbpd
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
| `FL<Hz>` / `Fl<Hz>`, `Fl` | `Fl2000`, `Fl` | `FL1000` | `Fl2000`, `Fl` | `Fl2000`, `Fl` | Low-pass: same pattern. Config Stethoscope & BP: 1000 Hz, half of the 2000 lines per second of the data output (`R4`, `Lsa2`, `Lba2`); 0.4 x the rate (800 Hz) would be safer against aliasing |
| `N0` / `N1`, `Ng`, `Nb` | `N0`, `Ng1`, `Nb0` | `N1`, `Ng1`, `Nb0` | `N1`, `Ng0`, `Nb0` | `N0`, `Ng1`, `Nb0` | Subtraction R - Ng x L + Nb. Config Stethoscope & BP: result in both ears, tune `Ng` while a sound is near the background microphone only. Config Listen to Mic: `Ng0` leaves the microphone signal alone |
| `Lsa<n>` / `Lba<n>` | `Lsa4`, `Lba4` | `Lsa2`, `Lba2` | `Lsa2`, `Lba2` | `Lsa1`, `Lba1` | Independent link factors. The presets initialize both factors equally. |
| `LH<n>` / `Lh` | `Lh` | `Lh` | `Lh` | `Lh` | Playback sample and hold or full-rate playback. |
| `Qr<n>` | `Qr20` | `Qr50` | `Qr20` | `Qr20` | Pressure readings per second (recommended 20 to 50) |
| `QF<Hz>`, `Qf<Hz>`, `Qf` | `Qf4`, `Qf` | `QF5` | `Qf4`, `Qf` | `Qf4`, `Qf` | Pressure low-pass: on at 5 Hz / cutoff only / off |
| `Qc<x>` | `Qc0.9762` | same | same | same | Pressure calibration factor |
| `Lp<n>` | `Lp1` | `Lp4` | `Lp1` | `Lp1` | Pressure output decimation (Config Stethoscope & BP: 50 / 4 = 12.5 values per second, 0.4 x that is the 5 Hz cutoff) |
| `Tl`, `Tr`, `Tn` | defaults | same | same | `Tl1300,16000`, `Tr700,16000`, `Tn8000` | Simulated tones and noise (only used with `a3`, `a4`) |
| `Lb`, `Lbm<n>`, `Lbp<dBm>`, `Lbpd`, `LB` | `Lb`, `Lbm3`, `Lbpd` | `Lb`, `Lbm0`, `Lbp0`, `LB` | `Lb`, `Lbm3`, `Lbpd` | `Lb`, `Lbm3`, `Lbpd` | BLE off first, then the BLE mode and power. Config Stethoscope & BP: Fast mode with 0 dBm (the default power of Balanced), then BLE on |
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
| Decimation | 4 per link, full-rate playback | 2 per link, full-rate playback | 2 per link, full-rate playback | 1 per link, full-rate playback |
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

The data on USB and BLE is taken after subtraction. `Lsa4` sends every fourth audio frame on USB, and `Lba4` does the same on BLE. Use `LH4` to hear the sample-and-hold effect independently.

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
| `LH<n>` with n above 1 and the low-pass off | Yes, playback samples are held for n frames. Set `FL` below 0.4 × rate / n to suppress aliasing. |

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
