# MediBrick Thermistor Board Firmware

Firmware for the MediBrick 3 channel thermistor board ([Thermistor_Brick](https://github.com/MediBrick/Thermistor_Brick)).
It reads up to three thermistors, each in a Wheatstone bridge, with the microcontroller's ADC and streams text over USB serial or BLE. Configure the instrument with line-based commands and save its profile with `Ps`.

Sketch: [Temperature_Firmware.ino](Temperature_Firmware.ino)

The current development target is the SparkFun Thing Plus ESP32-C5. The original sketch and command set are available in the [legacy firmware](../Temperature_Firmware_legacy/Temperature_Firmware_legacy.md).

Version 2.0.1 adopts the shared Status and Battery layouts, opens on Status at cold boot, and sends OLED address and data writes in separate foreground passes.

## Device information

### Supported boards

The sketch selects the configuration for the board you compile for.

| | ESP32 (SparkFun Thing Plus C, WROOM) | ESP32-S3 (Adafruit Feather ESP32-S3) | ESP32-C5 (SparkFun Thing Plus) |
|---|---|---|---|
| Thermistors | 3 | Up to 2 | 3 |
| ADC channels | 6 | Up to 4 | 6 on ADC1 |
| Default ADC channels | 6 | 4 | 6 |
| Total ADC sampling rate (all channels together) | 20 kHz to 2 MHz | 611 Hz to 83.3 kHz | 611 Hz to 83.3 kHz |
| Bytes per conversion result in a DMA frame | 2 | 4 | 4 |
| Largest DMA frame | 4092 bytes = 2046 samples | 4092 bytes = 1023 samples | 4092 bytes = 1023 samples |
| Bits per conversion | 12 | 12 | 12 |
| USB | USB-UART bridge, the baud rate is the real line rate | native USB, the baud rate is ignored | native USB Serial/JTAG, the baud rate is ignored |

The Feather ESP32-S3 is limited to two thermistors and four ADC channels. GPIO3 (SDA) and GPIO4 (SCL) stay reserved for STEMMA QT so the MAX17048 battery gauge remains available for low-voltage detection.

Each thermistor needs two ADC channels for the A and B sides of its Wheatstone bridge. The full-bridge converter subtracts the second channel from the first, giving A − B in the firmware's channel order. The table maps the thermistor board's J1 pad names to each controller's GPIOs and ADC channels. [Thermistor board assembly](https://github.com/MediBrick/Thermistor_Brick/blob/main/assembly.md)

**Why so few channels.** The continuous (DMA) ADC mode can only sample channels of one ADC unit, so all bridge outputs must be on ADC1.
The Adafruit Feather ESP32-S3 has only 5 free ADC1 pins, two of the ADC1 pins (GPIO3, GPIO4) are used by I2C (STEMMA QT). The ESP32-S3 also samples at most 83.3 kHz in total, the ESP32 on the Thing Plus up to 2 MHz.

Pad of the J1 header on the thermistor board and the ADC channel it is connected to:

| Pad | Function | Thing Plus C | Feather ESP32-S3 | Thing Plus ESP32-C5 |
|---|---|---|---|---|
| A5 | thermistor 1, A | GPIO33, ADC1-CH5 | D9, ADC1-CH8 | A5, GPIO6, ADC1-CH5 |
| A4 | thermistor 1, B | GPIO32, ADC1-CH4 | D10, ADC1-CH9 | A4, GPIO5, ADC1-CH4 |
| A3 | thermistor 2, A | GPIO34, ADC1-CH6 | D5, ADC1-CH4 | A3, GPIO4, ADC1-CH3 |
| A2 | thermistor 2, B | GPIO39, ADC1-CH3 | D6, ADC1-CH5 | A2, GPIO3, ADC1-CH2 |
| A1 | thermistor 3, A | GPIO36, ADC1-CH0 | — | A1, GPIO2, ADC1-CH1 |
| A0 | thermistor 3, B | GPIO35, ADC1-CH7 | — | A0, GPIO1, ADC1-CH0 |

For the ESP32 Thing Plus C, follow the GPIO numbers in the table when checking the firmware wiring against the board. [SparkFun Thing Plus C schematic](https://docs.sparkfun.com/SparkFun_Thing_Plus_ESP32_WROOM_C/board_files/schematic.pdf) · [Espressif ESP32 ADC channel mapping](https://docs.sparkfun.com/SparkFun_Thing_Plus_ESP32_WROOM_C/component_documentation/esp32_soc_datasheet_en.pdf)

D11 and D12 are analog-capable on ADC2. The firmware samples the thermistor bridges on ADC1. [Adafruit Feather ESP32-S3 pinout](https://learn.adafruit.com/adafruit-esp32-s3-feather/pinouts)

On the Thing Plus ESP32-C5, Qwiic uses GPIO23 (SDA) and GPIO24 (SCL), leaving all six ADC inputs available. [SparkFun schematic](https://cdn.sparkfun.com/assets/1/9/7/4/2/SparkFun_Thing_Plus_ESP32_C5.pdf), [Espressif ADC pin assignments](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32c5/schematic-checklist.html#adc), [ESP-IDF ADC limits](https://github.com/espressif/esp-idf/blob/v5.5/components/soc/esp32c5/include/soc/soc_caps.h).


### Output

Each reported sample is a CRLF-terminated CSV row sent to the selected USB and/or BLE link. Telemetry is header-free. Send `H` over USB or BLE to see the field header for the current mode and channel count on that link. For example, `H` in temperature mode with three thermistors returns

```text
[#] TEMPERATURE_FIELDS,thermistor_1_degC,thermistor_2_degC,thermistor_3_degC
```

A sample in that configuration looks like this

```text
36.40, 35.90, 22.10
```

| Mode | Fields in order | Units and representation |
|---|---|---|
| `m1`, full bridge | `thermistor_1_ohm` through `thermistor_N_ohm` | Integer ohms. An unusable resistance in a partially valid row uses the existing `0` sentinel. |
| `m2`, full bridge | `thermistor_1_degC` through `thermistor_N_degC` | Degrees Celsius to two decimals. Invalid calculations and values outside −50 to 150 °C are `nan`. The default coefficients are intended for calibration over 0–50 °C. |
| `m3`, full bridge | `bridge_diff_1_mV` through `bridge_diff_N_mV` | Signed integer millivolts, A − B in the firmware's channel order. |
| `m4`, half bridge | `adc_1_mV` through `adc_N_mV` | Integer millivolts, one field per configured ADC input in the order shown in the board pin table. |

A full bridge uses two ADC inputs per thermistor. Rows contain only new averaged samples. There is no on-wire timestamp or separate validity flag. The nominal interval between rows is the link’s decimation factor divided by `f`, in seconds. Queue drops and unusable bins can make the actual interval longer. When none of a bin's measurements are usable, or the running ADC stops delivering fresh bins, the selected streaming links get a rate-limited `[#]` notice outside the numeric stream. Off and a temporary pause produce no availability notices.

When the nominal BLE rate exceeds 20 rows/s, the firmware batches BLE telemetry until 105 bytes are queued or the batching wait reaches 80 ms. A queued command reply bypasses that wait while preserving FIFO order. Each link admits new telemetry only while its firmware queue stays within 512 bytes. The buffer reserves room for replies, and `Lss` and `Lbs` report queue depth and drops. The `Lbs` byte counter measures bytes accepted into the BLESerial TX queue. Use a host capture to measure delivery or reply latency.

On native USB, terminal read readiness and bus presence are tracked separately. If an attached host stops reading, the firmware keeps queued bytes and resumes from the unsent suffix. A confirmed hardware CDC detach clears the old session after debounce. TinyUSB also resets the firmware queue and partial command on a new mount event. The Thing Plus C UART bridge exposes neither terminal readiness nor cable presence to the sketch. `Lss` reports the available signals and the number of firmware queue resets.

Treat `[#]` lines and severity messages as text when plotting or reading numeric CSV. The field header's names describe the columns in order.
Commands are accepted on both links, even when telemetry is off. The issuing link receives `[#]` query replies at every log level and command results with the usual `[INFO]`, `[WARN]`, or `[ERROR]` filtering. Background diagnostics go to USB. BLE command replies require a subscription to the TX characteristic.

### ADC diagnostics

Use `i` to see accepted averaging bins, the requested and measured bin rates, the age of the last completed read containing bins, and the maximum drain timings. A bin contains one averaged result for each output field. The count includes complete bins read with output disabled and bins skipped by `Lsa` or `Lba`. The measured rate uses the last completed window of at least one second and is available while acquisition is running.

The bin age uses the ESP32 monotonic time at foreground read completion. Bins from the same read share that timestamp. The drain gap measures the interval between read starts, and the drain time includes the ADC read, calibration, and averaging. The count and maxima reset on successful ADC start or reconfiguration and remain available after stopping. AudioTools does not expose its DMA pool overflow count, so `i` reports it as unavailable. Link queue drops are reported separately under Outputs.

### Active ADC waiting

`Lq0` selects polling for the current session. `Lq1` enables foreground waiting, the default at boot, and `Lqd` restores that default immediately. These commands change a live setting outside the saved profile. `Lq` or `i` shows the setting, RTOS tick duration, and number of waits requested since boot. The ADC keeps converting during a wait, with the same sampling, averaging, and telemetry settings.

AudioTools does not expose a DMA-ready event through the stream interface. The foreground requests one RTOS tick after an ADC read yields no complete bin. It requires a tick of at most 1 ms and at least four ticks per configured DMA frame. Pending command or link work, a BLE batch about to expire, button deadlines, and panel work take priority. New USB or BLE input arriving during the wait can be serviced on the next pass.

Compare `Lq0` and `Lq1` at the same ADC settings with the panel attached. Compare the accepted-bin and row counts, ADC drain timings, reply times, CPU history, and queue drops with telemetry off and again with both links streaming. Measure battery current on the same workload with USB unplugged to quantify the effect on battery life.

### Driver status

The **Driver status** section of `i` shows the live state and failure count since boot for the ADC, I²C controller, MAX17048, and SSD1306. It retains each driver's last failed operation and available status after recovery. Panel transactions report the Wire return code, short transfer count, or unexpected register value. The C5 ADC adapter reports ESP-IDF calibration errors. AudioTools startup exposes a Boolean result, and its nonblocking read can return zero while waiting for samples.

Background faults go to USB. Repeated failures update the count and last error during an outage. A driver logs at most one fault per outage, with at least five seconds between reports even if it repeatedly fails and recovers. Recovery for a reported outage is logged once. The ADC and gauge recover when valid readings resume. The OLED recovers after a full frame transfer, and the I²C controller recovers after a successful bus and clock check. The status query remains available at `l5`.

### System resource diagnostics

`i` reports uptime in seconds and three values in bytes for internal 8-bit heap (`MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT`): current free space, the ESP-IDF minimum since boot, and the largest free block now.

Loop and CPU sampling runs about every 500 ms. The report uses intervals that ended in the last 10 seconds and shows the duration of the latest interval. Loop rate is the total foreground passes divided by their total elapsed time, with the lowest and highest interval rates. CPU busy time is estimated per core from the change in FreeRTOS idle runtime, with the latest value and recent range. A prolonged pause can lengthen an interval. CPU usage is reported when the installed FreeRTOS build provides per-core idle runtime in microseconds.

### Battery, display and button

The MAX17048 battery gauge stays on the shared I²C bus whenever the firmware is awake, including when acquisition is stopped. The optional 128×32 SSD1306 OLED at address `0x3C` shares the STEMMA QT or Qwiic bus. `o` turns off the panel and its charge pump for the current session. `O` restores the current page and selected contrast. Gauge monitoring continues with either setting. The legacy bus toggles `w0` and `w1` are retired.

* **Status** opens at cold boot and on deep-sleep wake. It shows the mode, acquisition and ADC state, USB and BLE readiness, and battery charge. Send `i` for the wake source.
* **Battery** shows the fillable battery icon, charge percentage, cell voltage, and signed charge rate. The left bar shows discharge and the right shows charge. The page shows `LOW BAT` when charge is below 10%.
* **Measurements** shows the run state, unit, and the latest thermistor values. Each reading has a fixed-width field. `MISSING` means no bin is available, `STALE` means the latest bin is too old, `INVALID` means the conversion failed, and `STOPPED` means acquisition is off. `RANGE` marks a value too wide for its field. The firmware prepares a new frame twice per second and transfers one region of up to 24 bytes per loop pass. Identical regions are skipped.
* A short press cycles Status → Battery → Measurements → Status. Releasing a wake button that was still held at startup leaves the wake page visible. Holding the button for 2 seconds starts shutdown and shows the sleep notice. On the ESP32-C5, shutdown can enter deep sleep with the button still down. Release the button, then press it again to wake the board. On the ESP32 and ESP32-S3, deep sleep starts once the button is released because their wake input uses a low level.
  Use GPIO27 (A10) on the SparkFun Thing Plus C, GPIO12 (D12) on the Adafruit Feather ESP32-S3, or GPIO0 on the SparkFun ESP32-C5 Thing Plus. On the C5, leave the `ALRT` solder jumper open and wire the button from GPIO0 to GND. [SparkFun schematic](https://cdn.sparkfun.com/assets/1/9/7/4/2/SparkFun_Thing_Plus_ESP32_C5.pdf) · [ESP32-C5 sleep modes](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c5/api-reference/system/sleep_modes.html)
* The SparkFun ESP32-C5 build drives GPIO26 high while awake and holds it low during deep sleep. With the factory `IO26/LP/3V3` jumper position, the peripheral regulator stays enabled. With the jumper set to `LP`, GPIO26 switches the `3.3V_P` rail. The Qwiic OLED follows that rail when `QPOW` selects `3V3P`. [SparkFun board guide](https://docs.sparkfun.com/SparkFun_Thing_Plus_ESP32-C5/hardware/hardware_overview#solder-jumpers)
* `s` shows the battery level and charge rate.

The foreground reads one MAX17048 register per pass and publishes voltage, charge, and charge rate together after a complete poll. The battery page shows **Gauge missing** until a sample is available, **Gauge stale** after a read failure or six seconds without a fresh sample, and **No battery** when the gauge reports 2.5 V or less. The low-battery warning starts below 10%.

An unavailable gauge or enabled OLED is retried every five seconds. Startup and awake recovery use checked Wire exchanges with a 5 ms timeout. Awake device checks run in foreground steps between ADC drains and link service. The enabled OLED also gets a presence check after five seconds without a frame transfer. `i` reports controller recovery, the gauge and OLED states, and each driver's last error. A successful controller restart can still leave a peripheral unavailable.

Use `Li` for 100 kHz or `LI` for 400 kHz on the shared panel bus. `Lir` restarts the controller at its active clock, or the selected clock if the controller is unavailable. It discards any partial gauge sample and rechecks the gauge and enabled OLED. If the controller remains unavailable, the firmware retries the same recovery every five seconds. `i` shows the active or selected clock. Use `Oc` to inspect the selected and applied OLED contrast and `Oc<0–255>` to set it. Contrast takes effect when the OLED is available. Save clock and contrast with `Ps`. `O` and `o` apply until reboot or deep-sleep wake, including through `Lir`, `Pl`, and `Pr`.

In `i`, **Panel timing maxima since boot** shows the longest single gauge register read, OLED frame transaction, and screen render, in microseconds. The OLED skips unchanged regions and sends address commands and data bursts in separate foreground passes. Each data burst carries up to 24 bytes. The report also counts successfully sent OLED frame I²C bytes since boot. Render timing covers drawing one frame into memory. Failed transactions count toward the maxima, and operations that have yet to run show `unavailable (no samples)`. These timings cover scheduled panel work after initialization and reset at reboot or deep-sleep wake.

The sleep notice and reply drain use a timed transition. The C5 can enter button-requested sleep while the button is held. The ESP32 and ESP32-S3 wait for release for manual sleep. The firmware closes the BLE peer before stopping the radio and stops acquisition. It requests MAX17048 standby and checks the sleep bit. With I²C still open, it cancels pending OLED transfers and sends display-off (`0xAE`) followed by charge-pump disable (`0x8D 0x10`) when the pump may be on. It allows 5 ms before closing I²C and switching off the panel rail. The Feather holds STEMMA QT and NeoPixel power low during sleep. On wake, the firmware restores the bus, clears the gauge sleep bit, and enables the OLED pump before turning on the Status page. The `i` report retains the preceding sleep results across wake. A rejected manual sleep attempts to restore the previous peripherals and display selection. The `x` command uses the bounded reply drain and peripheral teardown before restarting.

#### Automatic low-battery shutdown

On stock board configurations, automatic low-battery shutdown is disabled because USB power is unsensed. Battery readings, the below-10% warning, and button-requested sleep are available. Both `i` and `s` report the cutoff policy. Use a protected LiPo pack.

For an assembly with a verified active-high 3.3 V external-power detector, configure the detector's dedicated `USB_POWER_SENSE_PIN`. With detection enabled and a working MAX17048, battery-only operation requests deep sleep after fresh readings remain at or below **3.30 V** for at least five seconds. The firmware confirms voltage and power before shutting down. If deep sleep is rejected, it retries with the loads stopped and preserves the saved profile.

With power detection enabled, startup checks the battery before enabling the OLED, BLE, or ADC. A battery-only cold boot at or below **3.30 V** returns to sleep. After low-battery shutdown, a fresh reading of **3.50 V** or higher permits battery-only wake. Connecting external power also permits startup. If the board remains asleep when USB is connected, press the wake button or reset. Qualification of the detector, cutoff, and charging recovery is specific to the assembled board. [SparkFun C5 charging](https://docs.sparkfun.com/SparkFun_Thing_Plus_ESP32-C5/hardware/hardware_assembly) · [Feather power management](https://learn.adafruit.com/adafruit-esp32-s3-feather/power-management) · [Shared firmware shutdown requirements](../../Frimware_Specifications.md#automatic-low-battery-shutdown)

### Limitations

The ADC runs continuously and every output sample is the average of `bin size` ADC samples ("binning"). The limits that follow from this are:

* **ADC rate.** `channels x output rate x bin size` is the total ADC sampling rate. It must be within the range of the chip (table above).
  A high output rate therefore needs a small bin size, a low output rate a large one. Averaging more samples reduces noise.
* **Frame size.** `channels x bin size` must fit in one DMA frame. This limits the bin size to 1023 / channels on the ESP32-S3 and ESP32-C5 and 2046 / channels on the ESP32.
* **Data link.** Each link can carry a limited number of rows per second. This depends on the line length, which is about 8 characters per thermistor plus 2.
  Conservative defaults are used for the sustainable rate of each link and can be changed (`Lsu`, `Lbu`):

  | Link | ESP32-S3 | ESP32 | ESP32-C5 |
  |---|---|---|---|
  | USB | 200 kBytes/s | 40 kBytes/s (80% of the UART baud rate) | 40 kBytes/s |
  | BLE | 30 kBytes/s | 25 kBytes/s | 25 kBytes/s |

  The ESP32-S3 limits are about a quarter of what was measured on a streaming test program (USB 870 kBytes/s, BLE 129 kBytes/s). The ESP32 BLE and ESP32-C5 limits are estimates.
  The per-link estimates shown by `i` help choose a streaming workload. The selected links and estimates have no effect on ADC rate or bin size.
  When an active link cannot keep up, the firmware drops whole telemetry rows to reserve space for command replies. Use `i` or the link's status command to see the drop counts.
* **ADC accuracy.** The ESP32 ADC is not very linear. Calibration values stored in the chip are applied, and averaging reduces noise.
* Changing channels, output rate, bin size or attenuation restarts the ADC. Samples in progress are discarded.

Use `i` for the current acquisition range, bin size limits, and estimated streaming capacity.

## Setting up the instrument

Connect with a serial terminal or BLE UART client. Use the configured baud rate on the USB–UART bridge, which defaults to 500000 baud. Native USB on the ESP32-S3 and ESP32-C5 ignores the baud rate. End commands with Enter and send `?` for the command menu.
The sequence below goes from the measurements on the board to the finished configuration. Do it once for each board and store the result in step 8.

Use `z` to pause or resume reporting on the selected links while acquisition continues. Use `<` and `>` to stop or start acquisition. Queries and logs appear as separate lines from the numeric rows. Use `l5` to suppress logs while keeping query replies available.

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

Use `c2` for one thermistor or `c4` for two. Use `c6` for three thermistors on the ESP32 Thing Plus C and ESP32-C5. On the Feather ESP32-S3, use `c2` or `c4` and keep I²C active for the battery gauge.

### 6. Output rate and bin size

Select the output rate in samples per second and thermistor, then the bin size (the number of ADC samples averaged for each output sample):

```
f50
n100
```

The total ADC rate `channels x output rate x bin size` must be inside the range of the chip. If a setting is rejected, the reply gives the applicable limits. For example, `n171` at `c6` and `f50` on the C5 gives:

```
[ERROR] Settings rejected: bin size is too large for this output rate and channel count
[ERROR]   Acquisition rate 1..13888 Hz at 6 channels
[ERROR]   Bin size    3..170 at 50 Hz output rate
```

* Changing the output rate (`f`) or the channels (`c`) moves the bin size into the valid range automatically if it no longer fits. A message tells you the new bin size.
* `n` is checked strictly. A bin size that is not valid for the current output rate is refused.
* A larger bin size averages more samples and gives less noise. Select the largest bin size that your output rate allows. That means: select the output rate first, then `n` as large as accepted.

### 7. Data output

Telemetry is off after every boot or deep-sleep wake. Use `z` to enable reporting on the selected links, `zS` to enable USB, `zB` to enable BLE, or `zA` to enable both. USB is the factory selection. `zs` disables USB if BLE is also selected.
Use `Lsa<n>` for USB and `Lba<n>` for BLE to transmit the first averaged sample and then every nth sample on that link. For example, `f50` with `Lsa1` and `Lba5` gives nominal rates of 50 USB rows/s and 10 BLE rows/s. `Lsr` and `Lbr` show these calculated rates. The ADC timing, averaging, and OLED refresh stay at their configured rates. Save both factors with `Ps`.
The default BLE name is `MediBrickThermistor`. Use a Nordic UART client such as SerialUI and subscribe to notifications for BLE telemetry and replies. The BLE client can also issue commands.

### 8. Check and store

Send `s` to show all settings and `i` to show the system information and the limits for the current settings. Check that the numbers are what you intended, then store them:

```
Ps
```

The board starts without waiting for a terminal. The factory profile starts acquisition in temperature mode (`A1`, `m2`). Use `A0` followed by `Ps` to start stopped on the next boot or deep-sleep wake. `m0` selects Off and can be saved with `Ps`. A saved Off mode keeps the ADC stopped even with `A1`. USB and BLE commands and the battery gauge remain available while awake. Select `m1`–`m4` before using `>` or `.` from Off. Telemetry starts off at boot and wake. The `i` report retains startup results.

A valid legacy schema-2 profile is loaded when a new profile is absent. It retains calibration and maps legacy full-bridge voltage mode (`m0`) to `m3`. Use `Ps` to store the new profile. The original profile stays available to the legacy sketch. `Pc` clears the current profile and prevents importing the legacy profile again. `Pl` and `Pr` apply settings in RAM while preserving the live run state if the ADC accepts the settings. Loaded UART settings take effect at reboot. Live profile loads apply BLE radio options and can close an existing BLE connection.

Schema-2 and schema-3 profiles retain calibration and other settings and default to factor 1 on both links. Schema 4 copies its shared factor to USB and BLE. Schema 5 keeps the two factors independently. Profiles from schemas 2–5 load with the previous panel defaults of 400 kHz and contrast 143. Half-bridge profiles from schemas 2–6 load as `m4`. Schema 7 uses measurement modes `m1`–`m4`. `Ps` writes schema 8, which adds Off and keeps the rest of the record layout. The firmware checks the complete NVS record after writing before acknowledging a save.

Profiles saved with I²C off load with the gauge bus enabled. A six-channel bus-off profile on the Feather ESP32-S3 loads with four ADC channels. Calibration, including the third bridge resistor values, is retained, and the bin size is adjusted only when required by the four-channel configuration. `Pd` previews the migration, `i` reports migration at boot or after `Pl`, and `Ps` stores the adjusted settings.

## Command reference

| Command | Description |
|---|---|
| `?` | help screen |
| `s` | show current settings and a copyable block of calibration and configuration commands. Replay BLE mode or power changes over USB if they would restart the live BLE link. |
| `i` | show system information and limits for the current settings |
| `T` / `Ts` | show cached full-bridge thermistor temperatures in °C / show cache status and freshness |
| `.` | toggle start / stop |
| `>` / `<` | start / stop |
| `x` | reboot |
| `m` / `m0` | show the selected mode and run state / select Off, stop acquisition, and keep the gauge available. Save the mode with `Ps`. |
| `m1` / `m2` / `m3` | full-bridge resistance in ohms / temperature in °C / voltage difference in mV |
| `m4` | half bridge, one voltage in mV per ADC input |
| `A` / `A0` / `A1` | show / disable / enable acquisition autostart. Save with `Ps`. |
| `c2`, `c4`, `c6` | Select two ADC channels per thermistor. Use `c2` or `c4` on the Feather ESP32-S3. |
| `Li` / `LI` | select a 100 kHz / 400 kHz panel I²C clock. Save with `Ps`. |
| `Lir` | restart the shared I²C controller at the active clock and recheck the gauge and enabled OLED. See `i` for results. |
| `O` / `o` | turn the OLED on / off for the current session. The gauge stays available. |
| `Oc` / `Oc<0–255>` | show or set OLED contrast. Save with `Ps`. |
| `f<Hz>` | output rate per thermistor, subject to the board's ADC limits and a command maximum of 65535 Hz |
| `n<bin>` | ADC samples averaged per output sample |
| `g<0-3>` | ADC attenuation |
| `Lq` / `Lq0` / `Lq1` / `Lqd` | Query foreground waiting, select polling, enable waiting, or restore the boot default (waiting on). |
| `v<mV>` | bridge supply voltage |
| `r<th>,<R1>,<R2>,<R3>` | bridge resistors of thermistor 1 to 3 in Ohm |
| `h<A>,<B>,<C>` | Steinhart-Hart coefficients |
| `z` | toggle continuous data display on / off |
| `H` | show the configured field header on the issuing link, even with acquisition or reporting stopped. In Off it reports that no records are configured. |
| `zs` / `zb` / `za` | switch off the data output to USB / BLE / both |
| `zS` / `zB` / `zA` | switch on the data output to USB / BLE / both (and turn the data display on) |
| `Lsa` / `Lsa<1..255>`, `Lba` / `Lba<1..255>` | show or set the USB / BLE telemetry decimation factor independently. Save with `Ps`. |
| `Lsu` / `Lsu<bytes/s>`, `Lbu` / `Lbu<bytes/s>` | show or set the USB / BLE usable payload estimate used in `i`, 500–4,000,000 bytes/s |
| `Lsr` / `Lbr` | show the calculated nominal USB / BLE telemetry row rate |
| `Lss` / `Lbs` | show USB / BLE transport status on the issuing link |
| `Ls<baud>` | set UART baud from 9600 to 2000000 for the next boot. Save with `Ps`. Native USB ignores the UART setting. |
| `Lb` / `LB` | stop / start BLE now (`Ps` saves it as the boot setting; BLE is on by default) |
| `Lbn<name>` | BLE name in printable ASCII. Names longer than 21 characters are shortened with a warning that shows the resulting name. Applies at the next radio start (`Lb`, then `LB`) or reboot. Save with `Ps`. |
| `Lbm<0-3>` | Select Fast (0, default), LowPower (1), LongRange (2), or Balanced (3). Changing the active mode restarts BLE. |
| `Lbp<dBm>` / `Lbpd` | Set BLE transmit power from −24 to +9 dBm on the active radio, or restore mode defaults by restarting BLE if it is running. Save with `Ps`. |
| `l` / `l<0-5>` | show or set the log level: 0 debug, 1 info, 2 warning, 3 error, 4 critical, 5 none (debug messages also need `DEBUG` defined when compiling) |
| `Ps` | save settings to non volatile memory |
| `Pl` | load and apply the saved profile, including live BLE settings |
| `Pd` | print saved settings |
| `Pc` | clear saved settings, the factory defaults apply after the next reboot |
| `Pr` | load the factory defaults into the running settings now (use `Ps` to save them) |

`Pl` and `Pr` preserve the live acquisition state when the loaded mode supports it. Loading Off stops acquisition. Loading a measurement mode from Off leaves acquisition stopped until `>` or `.`. At startup, a failed device configuration is retried with factory settings for that device. If a live transition is rejected, the firmware first tries to restore the previous configuration, acquisition and reporting. If rollback fails, it attempts factory settings for the affected device and records the result in `i`. The saved profile remains available. Applying a profile with a radio change can close the BLE connection. Follow the result over USB or reconnect and check `i`. The serial baud remains a boot setting.

`T` works with telemetry off and in any full-bridge reporting mode. It uses the latest completed ADC bin and reports stale or unavailable data explicitly. The freshness limit is the larger of one second or three nominal ADC read intervals, and `Ts` shows the active limit. With `m4`, use live mV telemetry to inspect individual ADC channels.

### Updating older command scripts

| Former command | Current command |
|---|---|
| `m0` used as a temporary stop | `<` |
| `w0` / `w1` used to turn the OLED off/on | `o` / `O`. The shared gauge bus stays active. |
| `La<n>` used for both telemetry factors | Set `Lsa<n>` and `Lba<n>` independently. |
| `Lu<bytes/s>` / `Lr<bytes/s>` | `Lsu<bytes/s>` / `Lbu<bytes/s>` for payload estimates. Use `Lsa` or `Lba` to control the transmitted row rate. |
| `Ln<name>` / `Lm<0-3>` | `Lbn<name>` / `Lbm<0-3>` |
| `Lt<dBm>` / `Lta` | `Lbp<dBm>` / `Lbpd` |
| `Lc<contrast>` | `Oc<contrast>` |

## Factory defaults

| Setting | Default |
|---|---|
| Output | temperature (`m2`) |
| ADC channels | 6 (ESP32 and ESP32-C5), 4 (ESP32-S3) |
| I²C and OLED | shared bus active, OLED enabled for the new session |
| Panel clock and contrast | 400 kHz (`LI`), 143 (`Oc143`) |
| Output rate | 50 Hz |
| Bin size | 168 |
| Attenuation | `g1`, 0 to 1.3 V on the C5 and 0 to 1.5 V on the ESP32 and ESP32-S3 |
| Bridge supply | 3320 mV |
| Bridge resistors | nominal 20k, 10k, 20k, see `DEFAULT_R` in the sketch |
| Steinhart-Hart | A = 0.001111285538, B = 0.0002371215953, C = 7.520676806e-8 |
| Autostart | on (`A1`) |
| Foreground wait | on (`Lq1`) when the timing guard allows |
| Telemetry | off at boot, USB selected |
| Telemetry decimation | every sample (`Lsa1`, `Lba1`) |
| USB limit | 200000 bytes/s (ESP32-S3), 40000 bytes/s (ESP32 and ESP32-C5) |
| BLE limit | 30000 bytes/s (ESP32-S3), 25000 bytes/s (ESP32 and ESP32-C5) |
| BLE | on, `MediBrickThermistor`, Fast mode, mode-default transmit power |
| UART baud | 500000 |
| Log level | 1 (info) |

The defaults are in the sketch (`DEFAULT_*`, `SYS`) and are used when nothing is stored.

## Source layout

[`Temperature_Firmware.ino`](Temperature_Firmware.ino) owns the board defaults, startup, scheduling, commands, saved profiles, and telemetry. [`TemperatureAdc.h`](TemperatureAdc.h) exposes ADC start, stop, completed bins, and diagnostics. [`TemperatureAdc.cpp`](TemperatureAdc.cpp) owns the AudioTools streams, C5 channel calibration, DMA frame sizing, and bin averaging. [`DriverDiagnostics.h`](DriverDiagnostics.h) provides the fault and recovery tracking used by the ADC and panel drivers.

## Building

In Arduino IDE, select SparkFun ESP32 Thing Plus C, Adafruit Feather ESP32-S3, or SparkFun ESP32-C5 Thing Plus from the Espressif ESP32 board package. For the ESP32-S3 and ESP32-C5, set **USB CDC On Boot** to **Enabled** to use native USB for commands and streaming.

For the SparkFun ESP32-C5 Thing Plus with Arduino ESP32 core 4.0.0, use `CDCOnBoot=default`. The C5 build requires the ESP32-C5 [NimBLE host-task shutdown patch](../nimble-2.6.0-c5-shutdown.patch). The Linux and PowerShell dependency installers pin the tested NimBLE-Arduino 2.6.1 commit in the [MediBrick fork](https://github.com/uutzinger/NimBLE-Arduino/tree/medibrick-2.6.1-c5). They verify the Git commit, since a stock install can report the same library version. From the Software directory, update only NimBLE and keep a backup of the old copy outside Arduino's library search path:

```bash
./install_libraries.sh --nimble-only --force
```

```powershell
powershell -ExecutionPolicy Bypass -File install_libraries.ps1 -NimBLEOnly -Force
```

Run the full dependency installer on a new sketchbook. For the tested Linux CLI configuration, select the installed fork and UUtzinger_BLESerial explicitly:

```bash
arduino-cli compile --verbose \
  --fqbn esp32:esp32:sparkfun_esp32c5_thing_plus:CDCOnBoot=default \
  --library "$HOME/Arduino/libraries/NimBLE-Arduino" \
  --library "$HOME/Arduino/libraries/UUtzinger_BLESerial" \
  MediBrick_Temperature/Temperature_Firmware
```

The verbose output should select NimBLE-Arduino 2.6.1 from the sketchbook path above. If you set `ARDUINO_LIBS`, use the corresponding installed paths in the compile command.

#### NimBLE upgrade and qualification

Both installers check the upstream [NimBLE-Arduino tags](https://github.com/h2zero/NimBLE-Arduino/tags) for a newer stable version, including in check-only mode. The upgrade notice is informational. The installers continue to use the pinned fork commit if a newer version is available or the upstream lookup fails. The force option backs up and replaces an existing copy with the configured pin.

1. Start from the new upstream tag in the MediBrick fork. Verify that it includes the ESP32-C5 host-task shutdown fix and apply the patch if needed.
2. Build and flash the Temperature Firmware on the ESP32-C5. Test BLE reconnect and notifications, radio mode changes, explicit radio stop and restart, and repeated sleep and wake cycles. Verify that the NimBLE host task shuts down without an abort and that advertising resumes after a restart or wake.
3. Record the results in the [Temperature Firmware task list](TaskList.md), tag the qualified fork commit, and update the qualified version, branch, and exact commit in both installers.

The option `CDCOnBoot=cdc` selects **Disabled** on this board and core. The USB Serial/JTAG port can still enumerate in that configuration, so check that the compiler defines `ARDUINO_USB_CDC_ON_BOOT=1` when troubleshooting USB command access.

Libraries: AudioTools (arduino-audio-tools), NimBLE-Arduino, UUtzinger_logger, UUtzinger_BLESerial (BLE serial and `Linereader.h`), UUtzinger_RingBuffer, Adafruit GFX, Adafruit SSD1306, and SparkFun MAX1704x Fuel Gauge. They can be installed with `install_libraries.sh` / `install_libraries.ps1` in the Software folder.

Use UUtzinger_BLESerial 2.2.0 or a compatible newer build that provides `discardPendingTx()` and `disconnectClient()`. The explicit library path in the C5 compile command selects that copy when multiple BLESerial versions are installed. The sketch clears the old subscription's replies in polling mode. If bytes had already been handed to BLE, unsubscribing closes the peer connection and the client reconnects to resume. The transmit stall watchdog also closes the peer connection. In both cases the BLE radio stays running.

### Board verification

The ESP32-C5 Thing Plus has been exercised on USB and BLE, including native USB backpressure and unplug/replug on battery power, saved Off and active button wakes, and OLED and gauge recovery. The power bench measured battery-feed current with USB disconnected. Direct GPIO26 and Qwiic rail measurements were outside the bench scope. Automatic cutoff remains disabled on the stock build. The Feather ESP32-S3 and original ESP32 Thing Plus C builds passed compilation. Their hardware checks are deferred until those boards are available.

For hardware validation, start with the [remaining-board bench procedures](TaskList.md#remaining-board-pass-criteria). On the Feather, select **USB-OTG (TinyUSB)** with **USB CDC On Boot** enabled to exercise remount recovery. The Thing Plus C uses a USB–UART bridge at the selected baud rate and has no native USB session indication. For a suspected connection issue, compare `Lss` with `i` so you can see whether the transport changed while acquisition continued.
