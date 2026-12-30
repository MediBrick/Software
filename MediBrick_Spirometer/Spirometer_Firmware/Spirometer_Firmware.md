# MediBrick Spirometer Firmware

The firmware uses the Activity v2 controls for startup, battery and OLED service, USB and Bluetooth Serial, saved settings, and sleep. It reports signed SFM3300-D air flow and ELVH differential pressure over USB and BLE and integrates flow to measure breath volume. [Design](../Design.md) · [Implementation and bench checklist](TaskList.md)

Version v0.1.0-rc.2 adopts the shared Status and Battery layouts and sends only changed OLED regions when that reduces bus traffic. The candidate targets the 8 MB No-PSRAM Feather with Hardware CDC at 100 kHz. Reference-volume calibration and physical flow-direction verification remain open. Automatic low-battery shutdown is inactive. The bench checklist records the deferred fault-injection tests.

## Installation and startup

1. Run the MediBrick library installer for the SFM3300-D driver fork and Sensirion Core, UUtzinger_ELVH, BLESerial, NimBLE-Arduino, RingBuffer, logger, and Adafruit SSD1306 with GFX and BusIO. The installers request BLESerial 2.2.0 and NimBLE-Arduino 2.6.0 and accept newer compatible 2.x releases. [Bash installer](../../install_libraries.sh) · [PowerShell installer](../../install_libraries.ps1)
2. In the Arduino IDE, open [Spirometer_Firmware.ino](Spirometer_Firmware.ino) and select the matching **Adafruit Feather ESP32-S3** board, either **No PSRAM** or **2MB PSRAM**. For Hardware CDC, select **Hardware CDC and JTAG** for USB Mode, **Enabled** for USB CDC On Boot, and **UART0 / Hardware CDC** for Upload Mode. Retain the existing partition scheme when updating a board.
3. Connect the Feather to the Spirometer board on SDA and SCL with a common ground. Connect the button between **D9 (GPIO9)** and GND. Connect **D12 (GPIO12)** to the active-high boost enable. The boost supplies the SFM3300-D at `0x40` and the 5 V side of its I²C level shifter. Connect the `ELVH-M100D-HRND-I-N2A4` at `0x28` to the **3.3 V pressure socket**. Plug the optional 128×32 SSD1306 OLED at `0x3C` into the Feather's **STEMMA QT** connector so the firmware can switch its supply in deep sleep. The Feather's MAX17048 is at `0x36`.

The assembled board was bench-tested with the **8 MB No-PSRAM Feather**, **Hardware CDC**, and the **Default 8 MB** partition scheme. The PSRAM Hardware CDC and No-PSRAM TinyUSB targets also compile. For the first regulator check, use the [SFM3300-D bench sketch](../Design.md#sfm3300-d-bench-test), which boots with D12 low and uses the same `B`, `B0`, and `B1` commands.

Build the bench configuration from the repository root with Arduino CLI and ESP32 Arduino core 4.0.0.

```sh
arduino-cli compile --fqbn esp32:esp32:adafruit_feather_esp32s3_nopsram:USBMode=hwcdc,CDCOnBoot=cdc,UploadMode=default,PartitionScheme=default_8MB MediBrick_Spirometer/Spirometer_Firmware
```

On reset or D9 wake, the firmware loads the saved profile, enables STEMMA QT and the D12 boost, and waits 100 ms before opening shared I²C at the configured clock. It gives the gauge up to 1.2 seconds to produce a reading before acquisition or BLE. `i` retains that reading when available. The saved mode and `A0`/`A1` determine which sensors start sampling. The boost stays powered in `m0`, in pressure-only `m1`, and while acquisition is paused. On hardware wired with the heater across the boosted rail, the heater also runs while D12 is enabled. A failed boot-time flow start gets up to three foreground retries, spaced one second apart. Pressure and command handling continue between attempts. Send `>` to request another attempt.

The ELVH uses the always-powered 3.3 V socket. When flow starts, the firmware caches the sensor's serial number, article number, and factory scale and offset. The active conversion uses the SFM3300-D air constants of 120 counts/slm and an offset of 32768 counts. Use `i` on either link to see the retained startup report and current state. The optional USB terminal pause defaults to zero seconds and can be set with `kSerialTriggerSeconds` in the sketch. [SFM3300-D driver API](https://github.com/uutzinger/arduino-i2c-sfm3000/blob/main/API.md)

If OLED initialization fails at boot, the USB startup report and `i` prompt you to check the battery. The 5 V flow sensor requires the battery. The OLED and ELVH can also fail on the shared I²C bus while the 5 V rail is unpowered. With a charged battery connected, send `B1` to enable the boost if needed, then `Lir` to restart I²C and retry the OLED and sensors.

## USB and BLE commands

Use **New Line** in the Arduino Serial Monitor. The default UART rate is 500000 baud and native USB CDC ignores it. BLE is off by default. Send `LB` via USB and subscribe to Nordic UART Service notifications on **MediBrickSpirometer** in SerialUI or another BLE client. Both links accept CR, LF, or CRLF, with up to 127 characters of printable ASCII or tabs. Replies return on the link that sent the command. Operational logs are queued on USB as comment lines.

| Command | Function |
| --- | --- |
| `?` / `s` / `i` | Show help, current settings, or startup and live status with sensor identification. |
| `H` | Show telemetry fields on the issuing link, even while acquisition or reporting is stopped and at `l5`. |
| `m` / `m0` / `m1` / `m2` / `m3` | Show the mode, select Off, or select and start pressure only, flow only, or flow and pressure. `m3` is the default. `Ps` saves the selected mode, including Off. |
| `>` / `<` / `.` | Start, pause, or toggle acquisition in the selected mode. Select `m1`–`m3` before starting or toggling from Off. Send `>` to retry a failed start or an unresponsive sensor. Battery polling and commands continue while paused or in Off. |
| `B` / `B0` / `B1` | Show, turn off, or turn on the D12 flow supply. |
| `O` / `o` | Turn the OLED on or off for this session. Sensor acquisition and battery polling continue. |
| `Oc` / `Oc<0–255>` | Show or set OLED contrast. The default is 143. Save with `Ps`. A change made while the OLED is off takes effect when it turns on. |
| `A` / `A0` / `A1` | Show the current state or select whether acquisition starts at next boot. Save with `Ps`. A saved Off mode takes precedence over autostart. |
| `z` | Toggle CSV reporting on the selected links. Reporting starts off at every boot. |
| `zS` / `zs`, `zB` / `zb`, `zA` / `za` | Enable or disable USB, BLE, or both for CSV reporting. |
| `Ps` / `Pl` / `Pd` / `Pc` | Save and verify a profile, load and apply the saved profile, show the saved profile, or clear saved settings. |
| `Pr` | Apply factory defaults in RAM. Send `Ps` to save them. |
| `LB` / `Lb` | Start or stop BLE advertising. |
| `Lss` / `Lbs` | Show USB or BLE queue depth, losses, bytes accepted by the transport, and session status. `Lbs` also shows the active name, mode, controller power settings, and BLESerial statistics. |
| `Lbn<name>` | Set the advertised name for the next BLE start. Use 1–21 printable ASCII characters. Longer printable names are shortened with a warning. |
| `Lbm0`–`Lbm3` | Select Fast, LowPower, LongRange, or Balanced. A different mode restarts active BLE. Selecting the active mode keeps the peer connected. |
| `Lbp<dBm>` / `Lbpd` | Request BLE transmit power from −24 to +9 dBm, or restore the mode default. A numeric request applies immediately when BLE is running, subject to controller support and rounding. Restoring the default restarts an active radio when an override is configured. |
| `Lsa` / `Lsa<n>`, `Lba` / `Lba<n>` | Show or set USB and BLE decimation independently, from 1 to 255. Each link reports every nth eligible row. Both default to 1. Save with `Ps`. |
| `Lsr` / `Lbr` | Show the nominal USB or BLE CSV rate with fresh data, calculated as 25 rows/s divided by that link's decimation factor. In `m0`, the reply is 0 rows/s. |
| `Lsu` / `Lsu<bytes/s>`, `Lbu` / `Lbu<bytes/s>` | Show or set estimated usable USB or BLE payload throughput, from 500 to 4,000,000 bytes/s. Defaults are 200,000 for USB and 30,000 for BLE. These estimates do not throttle the streams. Save with `Ps`. |
| `Ls<baud>` | Set the host UART rate for next boot, from 9600 to 2000000 baud. |
| `Li` / `LI` | Set the shared I²C bus to 100 kHz or 400 kHz. Use the 100 kHz default on the current Spirometer assembly. The 400 kHz setting remains experimental because bench runs recorded flow read errors. |
| `Lir` | Restart the shared I²C controller at its current clock. Restore the requested sensors, battery gauge, and OLED state where they respond. Use `i` for the last attempt's results. |
| `Q` / `Qs` | Show the latest fresh ELVH pressure and temperature, or show ELVH configuration, sample age, and read diagnostics. |
| `Qz` / `Qz0` | Tare ELVH pressure with both ports at the same pressure, or clear the tare. Use `Qs` to check the result. |
| `Qa<address>` | Set the ELVH's expected 7-bit I²C address. For example, `Qa0x28` selects the default. |
| `Qt<A-D>` | Select the ELVH factory transfer function used to decode pressure. `QtA` selects the default. |
| `V` | Show capture state, current volume, the last completed breath, and the correction factor. |
| `VS` / `Vs` | Start or resume volume in `m2` or `m3` and add CSV columns, or stop, hold, and remove the columns. Save the selection with `Ps`. |
| `Vz` | Zero the trace and clear the breath result without changing whether integration is running. |
| `Vc` / `Vc<factor>` | Show or set the positive multiplier for all reported volume values. `Vc1` selects the default. Save with `Ps`. |
| `l` / `l<0–5>` | Show or set the diagnostic log level from debug through none. |
| `x` | Reboot. |

`B0` stops flow polling, interrupts an active volume capture, and keeps the boost off for the session until `B1`. Pressure has its own 3.3 V supply, although an unpowered 5 V branch can affect the shared bus on the BSS138 board. `B1` enables D12 and attempts to restart flow if acquisition is active in `m2` or `m3`. If flow startup fails, the boost stays on and the command reports the failure. Reboot or D9 wake returns to boost-on. If sleep is canceled, the firmware restores the previous boost setting and lets the rails settle before reopening I²C.

The pressure defaults are address `0x28`, transfer function A (10–90%), and −100 to +100 mbar. `Qa` and `Qt` change which address the firmware reads and how it converts the result. These commands apply to the firmware's configuration. They leave the factory-programmed sensor settings and calibrated range as supplied. In an active pressure mode, an unsuccessful probe leaves the previous pressure configuration in use. You can pause with `<` to stage the settings before connecting a sensor. Use `Ps` to save, `Pd` to inspect the saved settings, and `Pr` to load the defaults. Profiles saved before mode and volume correction were added use `m3` and a correction factor of `1.0`. [ELVH ordering codes and transfer curves](https://github.com/uutzinger/UUtzinger_ELVH/blob/main/API.md#elvh-part-number-lookup)

In running `m1` or `m3`, leave both pressure ports at the same steady pressure and send `Qz`. The firmware averages the next 100 accepted ELVH samples, usually about one second, and subtracts that zero from `Q`, CSV, and the OLED. `Qs` shows the zero that is currently applied, the tare state, and the sample count and span. The firmware gives the collection up to 2.5 seconds. Incomplete attempts retain the previous zero. `Qz0` clears it immediately. A completed tare survives pause and `Lir` at the same address and transfer function. Changing to a different address or transfer function, rebooting, or waking from deep sleep clears it. `Ps` does not save the tare.

Update terminal scripts to use the shared link commands.

| Older command | Current command |
| --- | --- |
| `La<n>` | `Lsa<n>` and `Lba<n>` for the same factor on both links |
| `Ln<name>` | `Lbn<name>` |
| `Lm<0–3>` | `Lbm<0–3>` |
| `Lt<dBm>` | `Lbp<dBm>` |
| `Lta` | `Lbpd` |
| `Pr1` | `Pr` |
| `V1` | `Vz` then `VS` to start from zero |
| `V0` | `Vs` to stop and hold |

`Ps` writes and reads back an NVS schema 7 record in the inactive slot, then selects that slot as the saved profile. `Pc` clears the saved profile, including development records, while preserving live settings. The schema numbers describe stored settings formats within this firmware's development. During bench development, the firmware also reads schema 1–6 records. Schemas 1–3 initialize both link factors from the saved `La` value, schemas through 4 use default payload estimates and shorten valid BLE names to 21 characters, and schemas through 5 use OLED contrast 143. Old profiles load with volume disabled.

`s` shows the live acquisition and reporting state followed by the current configuration. `Pd` shows the saved configuration or reports that it is missing, invalid, or unsupported. Both queries show reusable settings as individual command lines. `Pl` and `Pr` apply settings in RAM and preserve a paused acquisition. Loading `m0` stops acquisition. Use `s` to read back the resulting state.

When a loaded ELVH configuration fails, firmware tries the factory address and transfer function. If both probes fail during a live load, the firmware keeps the previous ELVH configuration when pressure was already running. The flow and link settings can still apply if pressure is unavailable. Startup and live profile loading try 100 kHz if the requested fast bus setup fails. BLE can retry startup with factory radio parameters. Mode selection takes effect even if a requested sensor is unavailable. Check `i` and `Lbs` for failures and fallback results. `i` retains failed clock and ELVH setup requests and the resulting configuration, as well as OLED and MAX17048 setup failure counts, until reboot or deep-sleep wake. A subsequent successful setup leaves the earlier failure available for inspection.

Query replies go to the issuing link with the `[#] ` prefix at every log level. Action acknowledgments and command faults use the configured severity threshold. Background firmware and BLE messages use the buffered USB diagnostic sink. Hardware CDC checks the USB plug signal, and TinyUSB CDC checks whether the device is mounted. Both track host readiness separately. A paused reader resumes from the first unsent byte. The old USB session queue and partial command are cleared after the bus presence signal has been absent for 100 ms, or on TinyUSB re-enumeration if the core kept reporting the old bus as mounted. BLE clients subscribe before issuing commands. An unsubscribe with submitted notifications or a sustained BLE transmit stall can close the peer while the radio stays up. Explicit stop, restart, reboot, and sleep give pending replies a bounded drain window. If BLE host teardown is incomplete, `Lbs` shows the failure and `x` can reset the device.

Telemetry starts off. Send `zS` for USB CSV, `zB` for BLE, or `zA` for both. Acquiring or selecting a mode does not enable telemetry. Send `m` for the current acquisition mode and `H` for the `[#] SPIROMETER_FIELDS` reply. The stream is header-free, and `H` reports no configured CSV fields in `m0`. Commands accept CR, LF, or CRLF. Replies and CSV rows end with CRLF.

In SerialUI, use Simple parsing for this CSV. When both links carry the same device stream, select one link for plotting to avoid duplicate samples. SerialUI plots by column position. Clear the chart when changing mode or toggling the volume columns, and use `H` to check the new layout.

| Mode | Sensor columns in order |
| --- | --- |
| `m1` | `pressure_time_us,pressure_mbar` |
| `m2` | `flow_time_us,flow_slm` |
| `m3` | `flow_time_us,flow_slm,pressure_time_us,pressure_mbar` |

Rows are eligible at up to 25 Hz before link decimation. In `m3`, if one sensor has fresh data, the other sensor's timestamp and value are blank. When a single selected sensor has no fresh data during acquisition, the enabled links get `[ERROR] No valid pressure data.` or `[ERROR] No valid flow data.` about once per second. With both sensors unavailable in `m3`, or with acquisition paused or in `m0`, the links get `[#] No valid sensor data.` at the same rate. These messages are outside CSV decimation. Each link drops whole new records when its pending output exceeds the telemetry budget, leaving room for command replies.

With `VS` selected in `m2` or `m3`, the row and `H` append `volume_l,max_inhaled_l,min_exhaled_l,tidal_l` in that order. The last three fields are blank until the first breath completes. All four values use the current `Vc` factor. `Vs` removes these columns and holds the values for `V`. In `m1`, `VS` returns an error and the stream has only the pressure fields.

`flow_time_us` and `pressure_time_us` are firmware timestamps recorded at the start of individual I²C reads. They are measured from boot and wrap about every 71.6 minutes. `flow_slm` is signed air flow in standard liters per minute, with positive exhalation and negative inhalation in the expected sensor orientation. Volume rises with inhalation. `pressure_mbar` is signed differential pressure in mbar. The main loop requests flow at intervals of at least 500 µs and pressure at intervals of at least 10 ms. Sensor, OLED, and battery transfers share the bus and can extend those intervals. Battery readings are available on the OLED and in `i`. Send `V` for volume state and results.

`i` reports the longest poll interval, longest gap between accepted samples, and longest driver read for each sensor. The read duration includes failed and stale attempts. Accepted sample rates are measured before telemetry decimation. Sensor counters reset when acquisition starts, and ELVH stale frames have a separate counter. The first `i` also establishes a timing baseline. Run it again at least 250 ms later for the foreground loop rate and the estimated CPU busy percentage for each core on supported builds. The window is shared by USB and BLE. Link byte counters measure acceptance by the local USB driver or BLESerial library. Use host captures to measure delivery.

The SFM3300-D histogram counts gaps between successive accepted samples in six ranges expressed in milliseconds. The ranges are under 1, 1 to under 2, 2 to under 5, 5 to under 10, 10 through 20, and above 20. The histogram covers the current flow run and resets when flow starts. Use two snapshots from the same run to measure a specific interval. Acquisition polls over the shared foreground I²C bus and yields between work. There is no configurable wait mode for `Lq` to select.

The Panel section of `i` reports the MAX17048 and OLED service attempt counts, total time, and longest attempt separately. The timing includes failed foreground transfers. Initialization and explicit device commands are reported separately through their error counters. Take two `i` snapshots to compare attempt counts and total service time over a test window. The maxima cover the boot session and survive `Lir`.

At 100 kHz, starting a volume capture limits OLED data writes to six payload bytes per transaction until capture ends. The foreground can poll flow between OLED transactions, and the battery gauge keeps its normal cadence. The OLED skips unchanged regions and uses a bounded full refresh when most of the display changes or after recovery. The `i` report counts successfully sent OLED frame I²C bytes since boot, including address and control overhead. The usual 12-byte OLED limit applies outside capture and at 400 kHz. Shared sensor reads use a 5 ms Wire timeout. Foreground panel transfers temporarily use 2 ms at 100 kHz or 1 ms at 400 kHz. Use the flow gap histogram to check the combined workload during a reference-volume capture.

If sustained read failures put either sensor into retry backoff, `i` shows that state and the last read error. USB diagnostics warn once per observed outage, with at least five seconds between warnings for each sensor, and log recovery after fresh readings resume. Brief failures still count in `i` at every log level.

### Shared I²C recovery

`Lir` drops cached samples, interrupts an active volume capture with its partial result retained, and reopens the controller at the active clock. If the controller is already offline it uses the configured clock. It leaves D12 and the selected measurement and reporting state as they were. A paused or Off session stays stopped. The firmware checks the gauge and OLED even while acquisition is stopped, and restores the OLED's requested power state. For an active flow measurement it first checks for a valid frame from the powered sensor, then uses the regular sensor startup sequence if that check fails. Send `VS` to resume an interrupted volume capture after recovery.

The `i` report retains the latest restart outcome, elapsed time, released line levels, and per-device results. Positive gauge and display status codes come from Wire. A negative status indicates a local transfer, identification, or initialization failure. A controller can reopen with an unavailable device. Devices that respond can continue servicing requests. If a line remains low, release the external fault before retrying `Lir`. The bench checklist records the boost-off recovery result and the deferred physical stuck-bus test. [Bench checklist](TaskList.md#6-align-startup-reboot-sleep-and-battery-protection)

## Breath volume

1. Select `m2` or `m3`, then send `VS` to start or resume. An explicit `VS` starts acquisition if paused. Use `Vz` to zero the trace and discard the last breath. The first accepted sample after starting, resuming, or zeroing sets the timestamp for the next integration interval.
2. Send `V` to display current volume and the last completed breath's maximum, minimum, and tidal volume. Send `Vs` to hold the result. Valid no-flow pauses leave integration running.
3. For calibration, set `Vc1` and complete a repeatable cycle with a known-volume syringe. Divide the reference liters by the reported tidal liters, enter that multiplier with `Vc<factor>`, and use `Ps` to save it. Changing the factor rescales live and held values.

The firmware integrates signed flow over the actual sample intervals using trapezoids and treats flow within ±0.1 slm as zero. A new direction must persist outside the deadband for 20 ms. A confirmed inhale followed by exhale supplies the inhaled maximum. The next confirmed inhale closes the breath and publishes the exhaled minimum and tidal range. Extrema can occur at interpolated flow reversals. A sample gap greater than 20 ms, pausing acquisition, or switching to pressure-only interrupts a running trace. Send `VS` to resume without integrating across the gap. `Lsa` and `Lba` control CSV output rate independently from integration.

Save `VS` with `Ps` to start a new zeroed trace when flow acquisition starts after reboot or deep-sleep wake. An `A1` profile in `m2` or `m3` starts it at boot. `A0` keeps acquisition paused until started, and a saved pressure-only or Off mode waits for a flow-capable mode. The profile stores the selection and correction factor. Captured volumes are session data, and link telemetry still starts off.

## Display and sleep

The OLED starts on the Status page after boot or D9 wake. Tap D9 to cycle through Status, Measurement, and Battery. Status shows the selected mode and live acquisition state, battery level, USB and BLE readiness, and flow and pressure health. The last row shows a low-battery warning, a current reading, or an operating detail. Send `i` for the wake source. Measurement shows cached sensor values or the live or held volume result. On the Battery page, the battery icon fills with the state of charge. The left bar shows discharge and the right bar shows charge, with full scale at 10% per hour. The page also shows the signed rate, voltage, percentage, and a low-battery warning below 10%. The gauge refreshes roughly every five seconds. It publishes all three values together, discards freshness on a failed transfer, and expires the reading after 10 seconds.

`o` blanks the display while leaving STEMMA QT power on and the I²C bus available to the sensors and gauge. The session's display choice and configured contrast survive `Lir` or a canceled sleep.

Hold D9 for two seconds and release to request deep sleep. Press D9 again to wake. After the link drain and BLE teardown, firmware checks that D9 is released, stops both sensors, and sends SSD1306 display-off and charge-pump-off commands. It then closes I²C, isolates SDA and SCL at the ESP32, and holds D12, STEMMA QT power, and NeoPixel power low. An OLED write failure is recorded and the rail shutdown can still proceed. A failed bus close, pin isolation, rail hold, or wake setup cancels sleep. [ESP32-S3 external wakeup](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/system/sleep_modes.html#external-wakeup-ext0) · [Feather power pins](https://learn.adafruit.com/adafruit-esp32-s3-feather/pinouts) · [SSD1306 charge-pump sequence](https://www.olimex.com/Products/Modules/LCD/MOD-OLED-128x64/resources/SSD1306.pdf#page=29)

The MAX17048 keeps its autonomous hibernate thresholds so it can track the battery during charging and discharging. Firmware clears forced sleep at initialization if it finds that bit set. The ELVH stays on the main 3.3 V rail after polling stops. After D9 wake, `i` reports the preceding shutdown's OLED acknowledgment, I²C release, GPIO holds, and gauge threshold readback. The assembled board drew 3.7 mA from the battery in deep sleep. Physical sleep rail checks and current measurements by component remain open. [MAX17048 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX17048-MAX17049.pdf) · [Hardware follow-ups](TaskList%20Hardware%20Modifications.md#reduce-deep-sleep-current)

On cancellation, firmware restores the rails and bus if shutdown reached those steps, then resumes requested acquisition, link reporting, and the session's OLED state. If I²C restoration fails, use `Lir`. Send `VS` to resume an interrupted volume capture. On wake, startup uses the saved profile and shows the Status page at the saved contrast. The wake button's first release is ignored if D9 was held through startup.

Automatic battery protection remains inactive until the assembly has a qualified external-power indication. The desktop-tested policy uses the shared specification's 3.30 V shutdown and 3.50 V battery-only restart thresholds. It requires fresh readings throughout a 20-second runtime confirmation window, restarts confirmation after a sample gap over 7.5 seconds, and waits for D9 to be released before allowing shutdown. The current firmware reports the initial gauge reading and continues startup. Board integration, wake-lock retention, and electrical qualification remain open. [Firmware task list](TaskList.md#6-align-startup-reboot-sleep-and-battery-protection) · [Shared specification](../../Frimware_Specifications.md#automatic-low-battery-shutdown)

## Desktop checks

Run `python3 MediBrick_Spirometer/tests/run_host_tests.py` from the Software repository root with a C++17 compiler. Add `--development-profiles` to check migration of the older settings records used during development. The regular suite covers the current saved-settings format and simulated interrupted writes, startup power and retries, battery decisions, pressure tare, flow timing and volume integration, command validation, and simulated I²C and link recovery. The [bench checklist](TaskList.md) records hardware qualification, including the deferred physical stuck-bus and real NVS interruption tests. Reference-volume calibration remains open.
