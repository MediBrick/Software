# MediBrick AFE44XX Firmware

Version v0.1.1 targets the AFE4490 on the SpO₂ Brick and streams signed red, infrared, and ambient ADC counts, with optional per-beat AC/DC ratios and beat intervals. The AFE4400 diagrams illustrate the signal path. That chip has a different register map and needs its own firmware configuration. [Shared firmware specification](../../Frimware_Specifications.md) · [Changelog](CHANGELOG.md) · [Legacy sketch](../AFE44XX_Firmware_legacy/AFE44XX_Firmware_legacy.ino)

## Build and wiring

Run the [Bash installer](../../install_libraries.sh) or [PowerShell installer](../../install_libraries.ps1) for AFE44XX, BLESerial, NimBLE-Arduino, RingBuffer, logger, and Adafruit SSD1306 with GFX and BusIO. The build uses Arduino ESP32 core 4.0.0 with AFE44XX 1.1.0, BLESerial 2.2.0, NimBLE-Arduino 2.6.1, RingBuffer 2.1.1, logger 3.0.0, and SSD1306 2.5.18. The gauge uses checked Wire transactions.

Build from the Software repository root. Select Hardware CDC and JTAG with CDC on boot on the Feather. Use the board's existing partition layout when uploading.

```sh
arduino-cli compile --fqbn esp32:esp32:adafruit_feather_esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,UploadMode=default MediBrick_SpO2/AFE44XX_Firmware
arduino-cli compile --fqbn esp32:esp32:adafruit_feather_esp32s3_nopsram:USBMode=hwcdc,CDCOnBoot=cdc,UploadMode=default,PartitionScheme=default_8MB MediBrick_SpO2/AFE44XX_Firmware
arduino-cli compile --fqbn esp32:esp32:esp32thing_plus_c MediBrick_SpO2/AFE44XX_Firmware
```

Numbers below are MCU GPIOs. The Feather uses the AFE signals from the SPO2 Brick assembly table. This firmware uses a separate active-low button connected to GND and enables its internal pull-up. On Feather that button is on **A5/GPIO8**, away from SCL on GPIO4 and the AFE alarm on GPIO12. Thing Plus C keeps the legacy firmware's GPIO4-to-GND button. Confirm wiring against the table before uploading, especially if the assembled button follows the assembly guide's active-high suggestion.

| Signal | Feather ESP32-S3 | ESP32 Thing Plus C |
|---|---:|---:|
| SPI SCK / MOSI / MISO | 36 / 35 / 37 | 18 / 23 / 19 |
| AFE CS / DRDY / PWDN | 6 / 13 / 5 | 15 / 12 / 25 |
| AFE RESET / PD alarm / LED alarm / DIAGEND | 10 / 12 / 9 / 11 | 14 / 32 / 26 / 27 |
| Button to GND | 8 | 4 |
| OLED and gauge SDA / SCL | 3 / 4 | 21 / 22 |

## Operator workflow

Open a serial terminal or subscribe with a BLE client, then send `?`. The bridge UART is fixed at 500000 baud. The factory profile selects `m1`, `A1`, and BLE advertising in Fast mode as `BLESerialDevice`. Telemetry begins off. Send `zS`, `zB`, or `zA` to stream to USB, BLE, or both. Send `<` to pause acquisition and `>` to resume. `m0` selects Off while retaining commands and the panel. `m1`, `m2`, and `m3` select the [optical streaming format](#data-output) and attempt to start acquisition. Use `Ps` to save a startup mode, autostart, optical settings, link factors, BLE settings, I²C clock and contrast.

## Block diagram

The front end combines a two-channel LED driver, a photodiode receiver, a timing controller, and an ADC.

<img src="./assets/AFE4400_Blockdiagram.png" alt="Block" width="400">

## Receiver
The receiver is a classical transimpedance amplifier with programmable gain and low pass filter. In addition, offset currents and a second stage amplification can be programmed.

<img src="./assets/AFE4400_Detector.png" alt="Receiver" width="400">

### Receiver Gain

The transimpedance amplifier feedback capacitor $C_F$ and resistor $R_F$ can be programmed independently for LED1 and LED2 in separate gain mode (`Xtg`). The factory shared mode (`XtG`) uses LED2's settings for both.

### Receiver Capacitor

`RC1<0-275>` or `RC2<0-275>`

The command accepts a request from 0 to 275 pF. **5 pF is the default and hardware minimum.** The driver chooses the closest available setting using the fixed 5 pF capacitance and switched capacitors of 5, 15, 25, 50, and 150 pF.

### Receiver Feedback Resistor

`RR1<n>` or `RR2<n>`, where `n` is −1 to 1000 kΩ.

The driver selects one of 10, 25, 50, 100, 250, 500, or 1000 kΩ. Requests of −1 and 0 select the hardware's no-feedback-resistor setting. **500 kΩ is the default.**

### Second Stage Gain

`Rg1<n>` or `Rg2<n>`, where `n` is −1 to 4.

| Value | Gain |
|-------|------|
| −1 | Stage bypassed |
| **0** | 1×, stage enabled |
|  1 | 1.5 |
|  2 | 2 |
|  3 | 3 |
|  4 | 4 |

### Receiver Filter

`RFC0` or `RFC1`

Selects the receiver's low-pass filter corner. The factory setting is 500 Hz.

| Value | Filter |
|-------|--------|
| **0** | 500 Hz |
| 1     | 1000 Hz |

### Receiver Cancellation Current

`RFB<0-10>`

Sets the photodiode cancellation current from 0 to 10 µA in 1 µA steps. The factory setting is 0 µA. Use a dark fixture to characterize residual offset. [TI AFE4490 receiver registers](https://www.ti.com/lit/ds/symlink/afe4490.pdf#page=74)

### Transmitter
<img src="./assets/AFE4400_Driver.png" alt="Transmitterer" width="400">

The SpO₂ Brick uses the internal H-bridge to drive the probe LEDs.

### Transmitter Voltage and Current Range

`TV<0-3>` selects the AFE4490 transmitter reference. `TC<0-3>` selects the LED current range. Factory settings are `TV0` and `TC0`.

voltage range     |       | 1   | **0/2** |   3 |         |
------------------|-------|-----|-----|-----|---------|
Voltage           |       | 0.5 | 0.75| 1   | V       |
**current range** | **1** | 50  | 75  | 100 | milliAmp|
**current range** |**0/2**| 100 | **150** | 200 | milliAmp|
**current range** | **3** |  0  |  0  |  0  | milliAmp|

The table gives nominal full-scale current during a pulse. The LED drive code determines the fraction of that range. [TI AFE4490 transmitter registers](https://www.ti.com/lit/ds/symlink/afe4490.pdf#page=76)

### Transmitter Power

`LP1<0-255>` or `LP2<0-255>`

The firmware writes independent LED drive codes from 0 to 255. The nominal pulse current is the selected full-scale current times the code divided by 256. The factory code is **24** for each LED. Use an optical fixture to check both channels for clipping and confirm the current on the assembled board. [TI AFE4490 LED drive equation](https://www.ti.com/lit/ds/symlink/afe4490.pdf#page=76)

## Measurement Timing

A timing sequences is set that for each loop a reading at LED1 and LED2 is available as well as the corresponding ambient light levels. Ambient light level is subtracted from the readings at LED1 and LED2 in the AFE.

A standard timing sequence from the data sheet is used and can be modified with a factor. If factor is 1.0, the default values are used. This results in a measurement sequence executing 500 times per second. For other Factor values, timing values are multiplied with $Factor$ but the reset pulse length and sampling offset is not altered.

The driver writes `PRPCOUNT = floor(8000 × factor) − 1`. The accepted factor range of 0.1 to 8 corresponds to a period of 800 to 64,000 timer clocks. With the nominal 4 MHz timer clock, the programmed repetition rate is `4,000,000 / (PRPCOUNT + 1)`.

The measurement process is:

- Turn LED on
- Sample Signal
- Turn LED off
- Reset ADC
- ADC Conversion

To measure ambient, LED1 and LED2 a fixed sequence is used:

  1. Ambient LED2 (LED1&2 off)
  2. LED1
  3. Ambient LED1 (LED1&2 off)
  4. LED2
  5. Repeat

The default timing for an 8,000-clock period (`PRPCOUNT = 7999`) is:

|             |        On|    Sample|   Convert| ADC Reset|
|-------------|----------|----------|----------|----------|
| LED2        | 6000-7999| 6050-7998|    4-1999|       0-3|
| LED1        | 2000-3999| 2050-3998| 4004-5999| 4000-4003|
| Ambient LED2|          |   50-1998| 2004-3999| 2000-2003|
| Ambient LED1|          | 4050-5998| 6004-7999| 6000-6003|

This results in LED pulses of 0.5ms and 500 background subtracted measurements for both channels per second.

### Averaging

`Ma<1-16>` sets the AFE's `NUMAV` register field. The default `Ma4` writes 4, which means five conversions per average on the AFE4490. The hardware caps averaging at 16 conversions. [TI AFE4490 CONTROL1 register](https://www.ti.com/lit/ds/symlink/afe4490.pdf#page=72)

#### AFE4490 hardware options

An uppercase final letter turns an option on, and lowercase turns it off. Repeating a command leaves the option in the selected state. These commands replace the numbered toggles. Use `s` to see replayable settings and `Ps` to save them.

| On / off | Option | Factory default |
|---|---|---|
| `XtG` / `Xtg` | Shared / separate receiver gain | **Shared** |
| `XtT` / `Xtt` | Digital output tri-state | **Off** |
| `XtH` / `Xth` | H-bridge / push-pull LED driver | **H-bridge** |
| `XtB` / `Xtb` | Internal ADC bypass | **Off** |
| `XtR` / `Xtr` | Receiver power | **On** |
| `XtL` / `Xtl` | LED transmitter power | **On** |
| `XtA` / `Xta` | AFE power | **On** |

In shared mode, the AFE4490 uses LED2's feedback capacitance, feedback resistance, and second-stage enable and gain for both channels (`RC2`, `RR2`, `Rg2`). Separate mode uses each channel's own settings. The factory defaults are 5 pF, 500 kΩ, and enabled 1× gain.

Use normal digital outputs on the brick's dedicated SPI bus. Tri-state is an engineering control for shared SPI designs.
The brick routes the probe LEDs through TXP and TXN for H-bridge drive. Push-pull is for a common-anode LED connection.
Optical acquisition requires the internal ADC and all three power blocks. Bypassing the ADC or turning off a required block pauses acquisition. Restore the required settings and send `>` to resume.
[TI AFE4490 register descriptions](https://www.ti.com/lit/ds/symlink/afe4490.pdf#page=74)

### Data output

Each accepted optical sample can produce one header-free CRLF-terminated CSV row on each selected link. Send `H` to get the full field list for the selected mode on the issuing link. `P` returns a cached, fresh sample in the seven-field `m1` format or an explicit availability message.

| Mode | Fields in order | Row length |
|---|---|---|
| `m0` | Acquisition off | No rows |
| `m1` | `time_us,ir_counts,red_counts,ir_ambient_counts,red_ambient_counts,ir_raw_counts,red_raw_counts` | 7 fields |
| `m2` | `time_us,ir_counts,red_counts` and, for a new valid beat, `ac_dc_ir,ac_dc_red` | 3 or 5 fields |
| `m3` | `time_us,ir_counts,red_counts` and, for a new valid beat, `ac_dc_ir,ac_dc_red,beat_interval_us` | 3 or 6 fields |

Columns 1–3 always identify the current optical sample. In `m2` and `m3`, columns 4 and 5 contain the two dimensionless ratios, and column 6 in `m3` is the interval in microseconds. Each link appends the latest available beat once, on its next successfully queued optical row after confirmation. Link decimation and congestion can delay that row. If several beats finish before a link can queue a row, it gets the most recent result. `time_us` remains the optical sample timestamp on all rows.

| Field | Meaning |
|---|---|
| `time_us` | DRDY timestamp in microseconds since boot, wraps about every 71.6 minutes |
| `ir_counts`, `red_counts` | AFE ambient-subtracted IR and red ADC counts |
| `ir_ambient_counts`, `red_ambient_counts` | Ambient ADC counts for each channel |
| `ir_raw_counts`, `red_raw_counts` | Raw IR and red LED ADC counts |

The AFE supplies the samples and applies `Ma` averaging in hardware. Timing factor `Mt` scales the programmed period, nominally 500 DRDY edges/s at factor 1 with the original clock. Use `i` to see accepted sample rate, edges, missed edges and reads interrupted by a new edge. A read interrupted by a new edge is discarded because the six registers may hold samples from different cycles. `Lsa` and `Lba` decimate accepted samples independently and do not lower the AFE rate. A slow link can lose whole rows. See the drop counters in `Lss` and `Lbs`.

### Commands and migration

| Commands | Function |
|---|---|
| `?`, `H`, `i`, `s`, `l` / `l0`–`l5` | Help, CSV fields, diagnostics, settings, log level |
| `m` / `m0`–`m3`, `>` / `<` / `.`, `A` / `A0` / `A1` | Select mode, control acquisition, set autostart |
| `z`, `zS` / `zs`, `zB` / `zb`, `zA` / `za` | Toggle reporting or enable and disable individual links |
| `P` | Latest optical reading, replaces legacy `zz` |
| `Lsa` / `Lba` with optional factor 1–255, `Lss` / `Lbs`, `Lsr` / `Lbr` | Per-link decimation, queue status, and nominal row rate |
| `LB` / `Lb`, `Lbm0`–`Lbm3`, `Lbn<name>`, `Lbp<dBm>` / `Lbpd` | BLE on/off, mode, name and power. Modes are Fast (0), LowPower (1), LongRange (2), and Balanced (3). The name takes effect at the next BLE start. Power accepts −24 to +9 dBm. Replaces legacy `Lm`, `Ln`, `Lt` / `Lta`. |
| `Ps` / `Pl` / `Pd` / `Pc` / `Pr` | Save, load, inspect, clear, or restore factory settings in RAM. The first save writes the new complete record while legacy schema 1 remains readable when no new record exists. |
| `O` / `o`, `Oc` / `Oc<0–255>`, `Li` / `LI` / `Lir` | OLED power, query or set contrast, 100/400 kHz panel bus, retry controller and devices |
| `Ma1`–`Ma16`, `Mt0.1`–`Mt8`, `Mp0`–`Mp7` | Hardware averaging code, timer factor, and alarm mode. An out-of-range timing factor in a legacy profile falls back to 1. |
| `Rg1` / `Rg2` with −1–4, `RC1` / `RC2` with 0–275 pF, `RR1` / `RR2` with −1–1000 kΩ, `RFC` / `RFB` | AFE receiver engineering settings. Gain −1 disables the second stage. Resistor −1 and 0 both select 0 kΩ. |
| `TV` / `TC` with 0–3, `LP1` / `LP2` with 0–255 | AFE transmitter reference, range, and LED drive settings |
| `XtG/g`, `XtT/t`, `XtH/h`, `XtB/b`, `XtR/r`, `XtL/l`, `XtA/a` | Explicit [AFE4490 hardware options](#afe4490-hardware-options) |
| `a`, `w`, `h` / `t`, `r` / `p`, `c`, `(` / `)`, `x` | Reapply AFE settings, reset and leave acquisition paused, run diagnostics with or without timing readback, dump AFE or timing registers, reset sample counters, save or restore an optical RAM snapshot, and reboot |

## OLED, gauge and sleep

Status opens at cold boot and wake. Tap the button to switch to Battery, which shows percentage, voltage and signed charge rate. The left bar shows discharge and the right shows charge. The panel worker sends changed regions in bounded transfers and probes failed devices independently. The AFE SPI loop retains ownership of acquisition. The gauge refreshes about every two seconds, and publishes voltage, percentage, and rate together. OLED power commands leave gauge polling active.

Hold the button for two seconds and release to request sleep. The firmware stops the AFE and BLE, requests OLED charge-pump shutdown, and holds AFE PWDN low. A Feather switches off STEMMA QT only after Wire closes. `i` reports whether these steps completed. Automatic low-battery cutoff is disabled because the supported wiring has no qualified external-power indication. The below-10% warning is available from the gauge.

## SpO₂ optical pulse processing

### Measurement principle

In a transmission probe, the systolic pulse typically increases attenuation as arterial blood volume rises, reducing the light that reaches the photodiode. The signal recovers toward a maximum during diastole. With ADC counts oriented so that increasing counts represent increasing detected light, the IR minimum marks the systolic optical pulse. Confirm that polarity for both channels on the assembled probe using captured samples. The IR trough timestamps provide the beat-to-beat timing. [Optical and physiological basis of PPG](https://www.robots.ox.ac.uk/~davidc/pubs/ppg2012.pdf#page=3)

Pair each systolic minimum with the **preceding** diastolic maximum. Between two successive IR minima, the waveform recovers from the first minimum to a maximum and then falls to the second minimum. Assign that intervening maximum to the second minimum. Use the same pulse for the red measurement, allowing for a small difference in the timing of its extrema.

For each channel, track the slow baseline of the ambient-subtracted optical counts with a low-pass filter. Subtract that baseline to produce the waveform used for extrema detection and AC measurement. Take DC from the mean of the low-pass baseline over the same trough-to-trough interval. A completed, valid beat yields three values.

| Value | Calculation |
|---|---|
| `AC_ir / DC_ir` | IR maximum minus IR minimum on the baseline-subtracted waveform, divided by the mean IR baseline |
| `AC_red / DC_red` | Red maximum minus red minimum on the baseline-subtracted waveform, divided by the mean red baseline |
| `beat_interval_us` | Timestamp of the current IR minimum minus timestamp of the previous IR minimum, in microseconds |

The firmware publishes these ratios and the beat interval as described in [Data output](#data-output).

### Real-time algorithm

![Four panels showing curved baseline drift across four pulses, the rolling buffer and IR trough detector, the IR maximum search, and the two red search windows](assets/optical-pulse-algorithm.svg)

1. Obtain trend line with **Lowpass filter on both channels before link decimation.** In `m2` and `m3`, [`AfePulse`](AfePulse.cpp) receives every accepted pair of ambient-subtracted counts with timestamp. Each channel starts its 2-second low-pass baseline at the first usable input, subtracts the baseline, and smooths that difference with two cascaded 10 ms low-pass stages. The detector stores the resulting centered values and both baselines at about 100 Hz. If the acquisition rate is 100 Hz or lower, it stores every accepted sample. The 416-entry ring buffer retains about four seconds at 100 Hz.
2. **Detect local minima in the IR channel by switching states.** The detector tests each new centered IR sample as it enters the buffer. In the high-tracking state it updates the running high. Once IR drops by the threshold, it switches to tracking the minimum, replacing the candidate whenever a lower sample arrives. When the signal recovers by the threshold above that candidate, it confirms the trough, timestamps it at the minimum, and returns to tracking the high. The threshold is the greater of the IR noise floor and 25% of the recent pulse depth estimate. The noise floor has a 16-count minimum and increases with short-term changes in the input.
3. **Calculate and qualify the beat interval.** The first confirmed IR trough establishes a timing reference. For the next confirmed trough, calculate `beat_interval_us = current_ir_trough_us − reference_ir_trough_us` using the DRDY timestamp of each minimum. For example, troughs at 1,200,000 µs and 2,000,000 µs give an interval of 800,000 µs (800 ms). Using the minimum timestamps keeps the recovery time needed to confirm each trough out of the interval. Unsigned subtraction handles timer rollover. Intervals of 200–2,200 ms qualify for measurement. Within 200 ms, a shallow dip is skipped. If its depth reaches 60% of the recent pulse-depth estimate, the new trough replaces the reference and the short interval is discarded. This keeps successive fast pulses from combining into a single longer interval. The fall from the preceding maximum to the current trough can take less than 200 ms.
4. **Pair the extrema and calculate the AC/DC ratios.** Scan the buffer for the highest centered IR sample strictly between the two IR troughs and pair it with the later trough. For red, center one search window at the IR maximum and another at the later IR trough. Select the highest red local maximum in the first window and the lowest red local minimum in the second, using adjacent red samples to check whether each candidate is a local extremum. This lets the red extrema occur at slightly different times from the IR extrema. Each window extends on either side of the corresponding IR event by up to 40 ms, capped at one eighth of the beat interval. The detector waits for samples past the right edge of the red trough window before calculating.
5. **Calculate the AC/DC ratios.** Divide each channel’s centered peak-to-trough amplitude by the mean of its baseline over the IR interval.
6. **Reject compromised beats and publish valid ones.** The detector suppresses the result if either DC level is too small, either amplitude is below its noise floor, or valid red extrema are absent or out of order. An ADC rail, an accepted-sample gap greater than three expected sample periods, acquisition restart, or reapplication of AFE settings clears the history. Once a valid beat is available, the next eligible optical row on each enabled link can append its results. The row timestamp still belongs to the optical sample on that row.
