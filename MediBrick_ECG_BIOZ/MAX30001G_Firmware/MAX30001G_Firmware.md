# MediBrick ECG and bioimpedance firmware (MAX30001G)

Firmware 2.0.1 runs on the Adafruit Feather ESP32-S3. It uses the MAX30001G analog front end (AFE) for electrocardiography (ECG) and bioimpedance (BIOZ). The brick also has an SSD1306 OLED display, a MAX17048 battery gauge, and an active-high button. Use USB or Bluetooth Low Energy (BLE) Serial to send commands and receive data.

- [Installation](#installation)
- [Startup and operation](#startup-and-operation)
- [Telemetry records](#telemetry-records)
- [Commands](#commands)
- [ECG settings](#ecg-settings) and [BIOZ settings](#bioz-settings)
- [BIOZ scan and calibration](#bioz-scan-and-calibration)
- [MAX30001G diagrams](#max30001g-block-diagram)

## Installation

Build the [MediBrick MAX30001G firmware](MAX30001G_Firmware.ino) from this repository. Open `MediBrick_ECG_BIOZ/MAX30001G_Firmware/MAX30001G_Firmware.ino` in the Arduino IDE, or run the Arduino CLI command below.

Install the firmware dependencies from the repository root using the [Linux and macOS shell script](../../install_libraries.sh) or the [Windows PowerShell script](../../install_libraries.ps1).

- [UUtzinger MAX30001G](https://github.com/uutzinger/Arduino_MAX30001G) (the AFE driver library used by the firmware)
- [UUtzinger BLESerial](https://github.com/uutzinger/Arduino_BLESerial), [RingBuffer](https://github.com/uutzinger/Arduino_RingBuffer) and [logger](https://github.com/uutzinger/logger)
- [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino)
- [Adafruit GFX Library](https://github.com/adafruit/Adafruit-GFX-Library) and [SparkFun MAX1704x](https://github.com/sparkfun/SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library) register definitions

Select **Adafruit Feather ESP32-S3**, **Hardware CDC and JTAG**, and **USB CDC On Boot Enabled**. Use the board's SPI pins with CS on D6, INT1B on D12, INT2B on D13, and the active-high wake button on D9. The OLED at `0x3c` and MAX17048 at `0x36` share the Feather SDA/SCL bus. The default bus clock is 100 kHz.

Run this build from the repository root.

```sh
arduino-cli compile --fqbn esp32:esp32:adafruit_feather_esp32s3:USBMode=hwcdc,CDCOnBoot=cdc MediBrick_ECG_BIOZ/MAX30001G_Firmware
```

The [firmware task list](TaskList.md) records build results and open hardware qualification.

## Startup and operation

The factory profile selects Off (`m0`), disables acquisition autostart (`A0`), and enables BLE in Fast mode under the name `BLESerialDevice`. The firmware can start without a terminal. After the power check, acquisition starts if the saved profile has `A1` and a measurement mode selected. Telemetry starts off at every boot. Over BLE, subscribe to notifications on the TX characteristic before sending commands.

Send one command per line.

1. Select `m1` for ECG, `m2` for BIOZ, or `m3` for both. Mode selection stops the previous acquisition.
2. Send `>` to start, then `zS`, `zB`, or `zA` to enable USB, BLE, or both.
3. Send `H` for the current record fields, `s` for settings, or `i` for boot and runtime status. Query replies start with `[#] ` and remain available at `l5`.
4. Send `<` to stop. `Ps` saves the selected mode, `A` preference, AFE settings, radio and link settings, I²C clock, and OLED contrast.

Input accepts carriage return (CR), line feed (LF), or both (CRLF), with up to 127 characters per command. Replies and telemetry end in CRLF. Native USB CDC ignores the baud setting. On a UART build, the default is 2,000,000 baud and `Ls<baud>` applies at the next boot.

## Telemetry records

| Modes | Fields in transmitted order | Record trigger |
|---|---|---|
| `m0` Off | No telemetry fields | No acquisition |
| `m1` ECG | `ECG [mV]:`, optional `RR [ms]:` and `HR [bpm]:` | Available ECG FIFO batch |
| `m2` BIOZ | `BIOZ [Ohm]:` | Available BIOZ FIFO batch |
| `m3` ECG + BIOZ | `ECG [mV]:` when available, `BIOZ [Ohm]:`, optional `RR [ms]:` and `HR [bpm]:` | Available BIOZ batch, with accumulated ECG samples |
| `m4` ECG signal calibration | `ECG_Cal_[mV]:` | Available ECG FIFO batch |
| `m5` BIOZ signal calibration | `BIOZ_Cal_[raw]:` (ADC counts) | Available BIOZ FIFO batch |
| `m6` / `m7` impedance calibration | `BIOZ [Ohm]:` | Available BIOZ FIFO batch |
| `m8` BIOZ spectrum | `frequency_hz,magnitude_ohm,phase_deg`, with optional `reliability` for corrected external scans | Frequency rows followed by `[#] BIOZ scan complete` when the export queues successfully |

Grouped records contain space-separated values after each field tag. They omit missing groups. R-to-R intervals appear in the next record containing ECG data. A positive interval also produces a heart-rate value. Status ages and rates describe when the firmware drains the sample buffer. The records carry no per-sample timestamps or validity flags.

Send `H` to see the fields for the selected mode. Telemetry streams have no automatic headers. See [How to read a spectrum](#how-to-read-a-spectrum) for missing frequency bins, clipping, and the completion marker.

USB and BLE each have a decimation setting. A factor of 1 reports every eligible grouped record. Larger factors report one record out of each group of that size. The firmware attempts to queue a scan export as a batch on each enabled link, independently of decimation. If the batch cannot queue or the session ends before submission completes, the link's spectrum-loss counter increases. Use a host capture to check receipt.

Each link limits queued telemetry to 4 KiB and reserves space for an 8 KiB reply. A pause in USB reads preserves unsent data in the current session. A confirmed USB detach or TinyUSB remount clears the previous session's output. A BLE disconnect or unsubscribe also clears session data.

After five seconds with queued BLE output and no notification progress, the firmware requests a peer disconnect and leaves the radio available for reconnection. A radio stop, restart, or reboot gives queued replies up to 250 ms to drain, then allows up to 150 ms for the peer to disconnect. If radio shutdown remains incomplete, `Lbs` reports it and restarting the radio requires a reboot.

## Commands

Commands are case-sensitive. Put the value immediately after the command, as in `Bf8000`. A dash in the factory-default column marks a command that takes no setting.

### General commands

| Command | Function |
|---|---|
| `?` | Help screen |
| `s` | Show current settings |
| `a` | Apply pending AFE settings and leave acquisition stopped |
| `h` | Health check |
| `i` | Retained startup, system, AFE, link, I²C and power status |
| `H` | Field headers for the current mode |
| `E` / `B` | Latest fresh ECG / BIOZ reading or availability |
| `r` / `t` / `p` | `r` shows status, device information, interrupt and configuration registers. `t` shows the status register. `p` shows configuration registers |
| `x` | Reboot |

### Data and start/stop

| Command | Function |
|---|---|
| `z` | Toggle data reporting on/off |
| `zs` / `zb` / `za` | Data reporting off on USB / BLE / both |
| `zS` / `zB` / `zA` | Data reporting on on USB / BLE / both |
| `.` | Toggle start/stop |
| `>` / `<` | Start / stop the measurement |
| `A` / `A0` / `A1` | Show, disable or enable startup acquisition |
| `c` | Reset the session sample counter |
| `f` | FIFO reset |

### Measurement modes

Selecting a mode stops the previous measurement. Send `>` to start the selected mode.

| Command | Function |
|---|---|
| `m` / `m0` | Show mode and run state / select Off |
| `m1` | ECG |
| `m2` | BIOZ |
| `m3` | ECG + BIOZ |
| `m4` | ECG internal test signal |
| `m5` | BIOZ internal voltage test signal, reported as raw ADC counts |
| `m6` | [Internal BIOZ impedance calibration](#internal-bioz-impedance-calibration) using the MAX30001G test load |
| `m7` | [External BIOZ impedance calibration](#external-bioz-impedance-calibration) using the PCB’s 100 Ω resistor `R18` |
| `m8` | [BIOZ impedance spectroscopy](#bioz-scan-and-calibration) |

### Persistence

| Command | Function |
|---|---|
| `Ps` | Save settings to flash |
| `Pl` | Load settings from flash |
| `Pd` | Print the saved settings from flash |
| `Pc` | Clear the saved profile |
| `Pr` | Apply factory defaults in RAM |
| `(` | Save an AFE register snapshot in RAM |
| `)` | Restore the AFE register snapshot from RAM |

`Pl` applies the saved profile, including radio settings. It keeps acquisition running if the loaded mode supports it. AFE engineering changes take effect when you send `a`, select a mode, or start acquisition. After `a`, send `>` when you are ready to acquire again.

The AFE driver provides register readback and a communications health check. Some setup calls return no error code, so configuration and rollback still require bench qualification.

### Log level

| Command | Function |
|---|---|
| `l` | Show the current log level |
| `l0` through `l5` | Set the log level. 0 = debug, 1 = info (default), 2 = warnings, 3 = errors, 4 = critical, 5 = none |

### USB and BLE

| USB | BLE | Operation |
|---|---|---|
| `Lsa` / `Lsa<1–255>` | `Lba` / `Lba<1–255>` | Show or set grouped-record decimation |
| `Lss` | `Lbs` | Show queue, drop, and session status on the issuing link |
| `Lsu` / `Lsu<bytes/s>` | `Lbu` / `Lbu<bytes/s>` | Show or set the payload throughput estimate (500–4,000,000 bytes/s) |
| `Lsr` | `Lbr` | Nominal grouped-record rate after decimation |

`LB` and `Lb` start and stop BLE. `Lbn<name>` selects a name for the next radio start. The firmware accepts printable ASCII and warns when it shortens a name to 21 characters. `Lbm0`, `Lbm1`, `Lbm2`, and `Lbm3` select Fast, LowPower, LongRange, and Balanced. A mode change restarts the active radio. `Lbp<dBm>` requests −24 to +9 dBm live and `Lbpd` restores the mode's default with a restart when needed.

### OLED Panel

`O` and `o` enable and disable the OLED for the session. `Oc` shows contrast and `Oc0` through `Oc255` set it. `Li` and `LI` select 100 kHz and 400 kHz. `Lir` reopens I²C at the current clock. The I²C worker restores panel settings and checks the gauge separately. The default display pages are Status, ECG/BIOZ detail, and Battery. A short D9 press advances through them. Frame updates use changed regions and bounded bursts. The gauge normally samples every two seconds, even with the OLED off. A complete battery sample expires after five seconds.

### Sleep and Battery

Hold button for two seconds and release it to sleep. A new active-high press wakes the brick. If a button is still held during wake, the firmware consumes the release before accepting another page or sleep action. Low-battery sleep entered with D9 held uses a timer retry until the button can arm level-triggered wake.

Battery-only cutoff is 3.30 V under load for 20 seconds. A battery-only wake after low-battery shutdown requires 3.50 V. State of charge below 10% gives a display warning. The firmware uses gauge voltage for cutoff and checks for external power independently of an open terminal. The stock build uses the hardware USB bus state and positive gauge charge rate as available power indications. A power-only charger may take time to register through the gauge. A board with a dedicated, logic-level VBUS indication can define `ECG_VBUS_SENSE_PIN`. After restoring power, press D9 or reset to restart. Use a protected single-cell pack.

Before sleep, the firmware stops acquisition and BLE work, reads back the AFE enable and interrupt state, turns the OLED and charge pump off, puts the gauge to sleep, releases I²C, and holds the Feather's unused rail enables low. Sleep failure details are retained for `i`. Manual sleep cancels if the I²C worker cannot release the bus. Low-battery sleep can proceed with a recorded worker failure, preserving the worker-owned bus and rail state. Measure the populated board's sleep current and qualify voltage thresholds on the actual assembly.

## AFE

### Reset commands

| Command | Function |
|---|---|
| `w` | Chip software reset |
| `y` | Chip synchronize |
| `k` | Clear the latched status flags |

### ECG settings

Start with the factory settings. `El255` automatically selects the ECG digital low-pass cutoff for the sample rate. To attenuate baseline drift, select the 0.5 Hz digital high-pass filter with `Eh1`. The default `Eh255` bypasses the digital high-pass filter. The board’s analog high-pass filter remains in the signal path.

| Command | Setting | Options | Factory Default |
|---|---|---|---|
| `Es` | ECG status | Show requested settings and applied ECG configuration | — |
| `Es<0-2>` | Acquisition rate | 0 = 128, 1 = 256, 2 = 512 samples/s | `Es1` (256 samples/s) |
| `Eg<0-3>` | Gain | 0 = 20, 1 = 40, 2 = 80, 3 = 160 V/V | `Eg2` (80 V/V) |
| `El<0-3,255>` | Digital low-pass filter | 0 = bypass, 1 = ~40 Hz, 2 = ~100 Hz, 3 = ~150 Hz, 255 = automatic by ECG rate | `El255` (~100 Hz with `Es1`) |
| `Eh<0-1,255>` | Digital high-pass filter | 0 = bypass, 1 = 0.5 Hz, 255 = automatic (bypass in the current firmware) | `Eh255` (bypass) |
| `Ee<2\|3>` | Number of leads | 2 = LA and RA, 3 = LA and RA plus a reference lead | `Ee3` (3 leads) |
| `Er<0\|1>` | Internal R-to-R detector | 0 = off, 1 = on | `Er1` (on) |
| `En<0\|50\|60>` | Notch filter | 0 = off, 50 = 50 Hz, 60 = 60 Hz | `En0` (off) |
| `Eq<1-100>` | Notch filter Q | 1–100. Higher Q makes the notch narrower | `Eq20` |

### BIOZ settings

Start with `Bd1` (4.10 Hz) for slowly varying impedance. Use `Bh0` to retain the steady component for absolute impedance readings. A digital high-pass filter can remove that component when the changes are of interest. The analog high-pass cutoff must be below the excitation frequency. At low excitation frequencies the driver may lower the requested cutoff. A lower cutoff can admit more mains interference.

The driver notes record historical measurements at 50 kHz. With the current clock, `Bf50000` selects 40.960 kHz. The factory request `Bf8000` selects 8.192 kHz, with a 0° demodulation offset (`Bp0`). [MAX30001G driver source](https://github.com/uutzinger/Arduino_MAX30001G/blob/main/src/max30001g.cpp)

Match `Bw` to the board wiring. Use `Bw4` when the drive and sense connections go to separate electrodes. Two-wire operation shares those electrodes and requires the corresponding jumper configuration. [Board assembly and jumper settings](https://github.com/MediBrick/ECG_BIOZ_Brick/blob/main/Assembly.md#configuration-options)

| Command | Setting | Options | Factory Default |
|---|---|---|---|
| `Bs` | BIOZ status | Show requested settings and applied BIOZ configuration | — |
| `Bs<0-1>` | Acquisition rate | 0 = 32, 1 = 64 samples/s | `Bs0` (32 samples/s) |
| `Bg<0-3>` | Gain | 0 = 10, 1 = 20, 2 = 40, 3 = 80 V/V | `Bg1` (20 V/V) |
| `Ba<0-7>` | Analog high-pass filter | 0 = 60 Hz, 1 = 150 Hz, 2 = 500 Hz, 3 = 1 kHz, 4 = 2 kHz, 5 = 4 kHz, 6 or 7 = bypass | `Ba1` (150 Hz) |
| `Bd<0-3>` | Digital low-pass filter | 0 = bypass, 1 = 4.10 Hz, 2 = 8.19 Hz, 3 = 16.38 Hz at `Bs1` or 4.10 Hz at `Bs0` | `Bd1` (4.10 Hz) |
| `Bh<0-3>` | Digital high-pass filter | 0 = bypass, 1 = 0.05 Hz, 2 or 3 = 0.5 Hz | `Bh0` (bypass) |
| `Bf<Hz>` | Excitation frequency | Request 125–128,000 Hz. The driver selects the nearest hardware frequency listed below | `Bf8000` (8,192 Hz applied) |
| `Bc<nA>` | Excitation current | Request 0–96,000 nA. The driver uses the discrete settings and frequency limits below, with a 55 nA minimum in normal acquisition | `Bc8000` (8 µA) |
| `Bp<-360..360>` | Demodulation phase | Request whole degrees. The driver clamps and rounds to the phase settings listed below | `Bp0` (0°) |
| `Bl<0\|1>` | Lead bias | 0 = off, 1 = on. The onboard resistor check (`m7`) forces bias off | `Bl1` (on) |
| `Bo<0\|1>` | Lead-off detection | 0 = off, 1 = on | `Bo0` (off) |
| `Bw<2\|4>` | BIOZ wiring | 2 = shared drive and sense electrodes, 4 = separate drive and sense electrodes | `Bw2` (2 wires) |

| Applied frequency | Maximum excitation current |
|---|---:|
| 128, 256, 512, or 1,024 Hz | 8 µA |
| 2,048 Hz | 16 µA |
| 4,096 Hz | 32 µA |
| 8,192 Hz | 80 µA |
| 18,204, 40,960, 81,920, or 131,072 Hz | 96 µA |

| Range | Available settings |
|---|---|
| Low current | 55, 110, 220, 330, 440, 550, 660, 880, or 1,100 nA |
| High current | 8, 16, 32, 48, 64, 80, or 96 µA, subject to the frequency limit above |

| Applied excitation frequency | Available phase settings |
|---|---|
| 40,960 Hz and below | 0° to 168.75° in **11.25°** steps |
| 81,920 Hz | 0° to 157.5° in **22.5°** steps |
| 131,072 Hz | **0°, 45°, 90°, 135°** |

### BIOZ scan and calibration

In `m8`, the scan walks through a set of excitation frequencies. At each frequency it collects samples at several demodulation phases and fits those measurements to estimate impedance magnitude and phase. The driver uses a cosine fit for external loads and a triangular fit for the built-in test resistor.

`Sf` selects the acquisition rate, `Sr` selects the sweep range, and `Sp` selects the phase points. These settings are independent. To shorten a scan, use the higher rate (`Sf1`), the reduced frequency range (`Sr0`), or four phase points per frequency (`Sp1`). For the broadest sweep, use `Sr1` and `Sp0`.

The driver discards samples after a frequency, phase, or filter change (`St`), or after a current change (`Sc`), before collecting samples for the fit. The current firmware starts each sweep from the current requested by `Bc`, which defaults to 8 µA. When autoranging is enabled, the driver can retry a frequency at another current if it detects an out-of-range or weak signal. With dynamic analog high-pass filtering, it uses 150 Hz for excitation at 2,048 Hz and above and 60 Hz at 1,024 Hz and below.

#### Fixed-current scan preset

`Sy1` sets the starting current and ceiling to 8 µA and disables autoranging, so all points in the scan use a nominal 8 µA unless you change the starting current with `Bc`. It selects an external four-wire scan at 64 samples/s over the reduced frequency range with four phase points per frequency. It also sets the analog high-pass cutoff to 150 Hz, the averaging target to 8 samples, and settling to 48 samples or 64 after a current change.

`Sy0` restores the 96 µA ceiling and enables autoranging. The other scan settings selected by the preset stay in effect.

#### How to read a spectrum

The driver can use finite but out-of-range phase measurements in the fit, so a clipped bin can still appear as a numeric impedance. With autoranging off, the scan proceeds without changing the current in response to clipping. If the external cosine fit has fewer than two finite phase points, it returns 0 Ω and 0°. Treat that pair as a possible failed fit.

The firmware omits a frequency row when neither magnitude nor phase is finite. If only one result is missing, it can appear as `nan`. The `[#] BIOZ scan complete` marker ends the exported sweep. Check the individual frequency rows for usable results. The optional reliability score uses the fitted magnitude and phase and the excitation frequency. The CSV has no dedicated clipping flag. External fixture validation covers a limited impedance and frequency range. [MAX30001G driver validation results](https://github.com/uutzinger/Arduino_MAX30001G/blob/main/Validation.md)

#### Scan controls (`m8`)

| Command | Setting | Options | Factory Default |
|---|---|---|---|
| `Sa<1-8>` | Averaging | Target 1–8 samples per frequency and phase point, after settling | `Sa8` |
| `Sf<0\|1>` | Acquisition rate | 0 = 32 samples/s, 1 = 64 samples/s | `Sf0` |
| `Sr<0\|1>` | Frequency range | 0 = 8 frequencies from 131,072 down to 1,024 Hz. 1 = 11 frequencies down to 128 Hz | `Sr0` |
| `Si<0\|1>` | Scan source | 0 = external BIOZ inputs, 1 = MAX30001G built-in test resistor selected by `Cr` | `Si0` |
| `Sp<0\|1>` | Phase points | 0 = all supported phases at each frequency (4, 8, or 16). 1 = 0°, 45°, 90°, and 135° at each frequency | `Sp0` |
| `Sh<0-2>` | Analog high-pass mode | 0 = select cutoff by frequency, 1 = use the fixed `Sv` setting, 2 = bypass | `Sh0` |
| `Sv<0-7>` | Fixed analog high-pass cutoff | Uses the `Ba` cutoff codes when `Sh1` is selected | `Sv1` (150 Hz) |
| `Sx<0-7,255>` | Internal-scan analog high-pass override | With `Si1` and `Sh0`, 0–7 select a `Ba` cutoff and 255 uses the per-frequency cutoff table | `Sx255` |
| `St<1-64>` | Settling after a phase, frequency, or filter change | Discard 1–64 samples before collecting data | `St24` |
| `Sc<1-64>` | Settling after a current change | Discard 1–64 samples. The firmware raises this setting to at least the `St` value | `Sc24` |
| `Sm<55-96000>` | Requested scan current ceiling | 55–96,000 nA. The driver selects discrete current levels subject to the excitation frequency | `Sm96000` (96 µA) |
| `So<0\|1>` | Current autorange | 0 = off, 1 = retry a frequency with adjusted current when the phase sweep is out of range | `So1` |
| `Sy<0\|1>` | Fixed-current scan preset | 0 = disable the preset, restore the 96 µA ceiling, and enable autoranging. 1 = apply the [fixed-current preset](#fixed-current-scan-preset) | `Sy0` |

#### External scan magnitude correction (`m8`, `Si0`)

| Command | Setting | Options | Factory Default |
|---|---|---|---|
| `Kp` | Show correction | Report the current correction setting, scale factor, and reliability score meanings | — |
| `Kr` | Reset correction in RAM | Disable correction and restore the scale factor to 1.25065. Use `Ps` to save the reset | — |
| `Kg<500000-2000000>` | Magnitude scale in ppm | 500,000–2,000,000 ppm corresponds to a multiplier of 0.5×–2.0× | `Kg1250650` (1.25065×) |
| `Ke<0\|1>` | Magnitude correction | 0 = off, 1 = multiply external scan magnitudes by the configured scale. Phase is unchanged | `Ke0` |

#### Internal calibration settings

| Command | Setting | Options | Factory Default |
|---|---|---|---|
| `Cr<1-100000>` | Nominal internal test resistance | Request 1–100,000 Ω in `m6`. An internal `m8` scan accepts up to 65,535 Ω and uses the chip’s discrete 625 Ω–5 kΩ test loads | `Cr1000` (1 kΩ) |
| `Cm<0-3>` | Internal test-load modulation (`m6`) | 0 = steady resistance, 1–3 = modulation depth selectors. The available steps depend on the selected resistance | `Cm0` |
| `Cf<0-4>` | Internal modulation rate (`m6`) | 0 or 4 = 4 Hz, 1 = 0.0625 Hz, 2 = 0.25 Hz, 3 = 1 Hz. Applies when modulation is enabled | `Cf3` |
| `Ce<0\|1>` | ECG test-signal polarity (`m4`) | 0 = bipolar, 1 = unipolar | `Ce1` |
| `Cb<0\|1>` | BIOZ test-signal polarity (`m5`) | 0 = bipolar, 1 = unipolar | `Cb0` |

### BIOZ impedance calibration

#### Internal BIOZ impedance calibration

`m6` measures the MAX30001G's built-in impedance test load. `Cr<Ohm>` requests a nominal resistance, which the driver maps to an available chip load. The factory setting `Cr1000` selects a nominal 1 kΩ load. `Cm0` leaves modulation off. For test loads that support modulation, `Cm1` through `Cm3` select the depth and `Cf<0-4>` selects the rate. The factory rate setting `Cf3` is nominally 1 Hz. The firmware reports the applied test-load settings when it configures the mode.

#### External BIOZ impedance calibration

`m7` checks the external BIOZ signal path against **`R18`, a nominal 100 Ω resistor** on the ECG/BIOZ PCB. The onboard bench setup closes `JP7` and `JP10` to connect `R18`, and closes `JP11` (`BN_DRVN`) and `JP13` (`BP_DRVP`) for two-wire drive and sensing. [Board assembly guide, 100 Ohm Test configuration](https://github.com/MediBrick/ECG_BIOZ_Brick/blob/main/Assembly.md#configuration-options)

The `m7` driver preset uses 8 µA excitation current and 80 V/V gain. Set the requested excitation frequency with `Bf` and the demodulation phase with `Bp`. The factory requests are `Bf8000` and `Bp0`. The `Cr` setting applies to the built-in test load.

## MAX30001G block diagram

The ECG path filters, amplifies, and digitizes the differential electrode signal. A separate R-to-R detector tracks beat intervals. The BIOZ path drives current through the load, senses the resulting voltage, and demodulates it at a selectable phase before digitizing it. The microcontroller reads the samples over SPI. [MAX30001G datasheet (PDF)](assets/max30001g.pdf)

<img src="assets/Blockdiagram.png" alt="MAX30001G block diagram with a differential ECG channel and R-to-R detector, a BIOZ channel with a current source and phase-adjustable demodulator, and a shared SPI interface." width="640" style="max-width: 100%; height: auto;">

### ECG input multiplexer

The ECG input multiplexer routes the positive and negative ECG inputs to the amplifier. It includes electrostatic discharge protection, lead-on and lead-off detection, polarity switches, lead bias, and a selectable internal test signal.

<img src="assets/ECG_InputMUX.png" alt="ECG input circuit showing the protection, lead detection, polarity switches, bias, and calibration voltage between the ECG electrodes and amplifier." width="640" style="max-width: 100%; height: auto;">

### BIOZ input multiplexer

The BIOZ input multiplexer routes the sense inputs to the BIOZ amplifier. Its switches also connect the current driver and programmable test loads for the internal impedance check. It includes lead detection, bias, and an internal calibration voltage source.

<img src="assets/BIOZ_InputMUX.png" alt="BIOZ input circuit showing separate drive and sense connections, lead detection, and switches for the internal programmable test loads." width="640" style="max-width: 100%; height: auto;">
