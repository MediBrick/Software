# MediBrick Spirometer Firmware

The firmware uses the Activity v2 controls for startup, battery and OLED service, USB and Bluetooth Serial, saved settings, and sleep. It reports signed SFM3300-D air flow and ELVH differential pressure over USB and BLE and integrates flow to measure breath volume. [Design.md](../Design.md)

## Installation and startup

1. Run the MediBrick library installer to get the SFM3300-D driver fork and Sensirion Core, UUtzinger_ELVH, BLESerial 2.0.1 or later in the 2.x series, NimBLE-Arduino 2.x, RingBuffer, logger, and Adafruit SSD1306 with GFX and BusIO. [Bash installer](../../install_libraries.sh) · [PowerShell installer](../../install_libraries.ps1)
2. In the Arduino IDE, open [Spirometer_Firmware_legacy.ino](Spirometer_Firmware_legacy.ino) and select **Adafruit Feather ESP32-S3 2MB PSRAM**. Under **Tools**, select **Hardware CDC and JTAG** for USB Mode, **Enabled** for USB CDC On Boot, and **UART0 / Hardware CDC** for Upload Mode.
3. Connect the Feather to the Spirometer board on SDA and SCL with a common ground. Connect the active-low button to **D12** and the board's boost enable to **D6**. Connect the SFM3300-D at `0x40` to the 5 V sensor side and the `ELVH-M100D-HRND-I-N2A4` at `0x28` to the **3.3 V pressure socket**. The optional 128×32 SSD1306 OLED is at `0x3C` and the Feather's MAX17048 is at `0x36`.

```sh
arduino-cli compile --fqbn esp32:esp32:adafruit_feather_esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,UploadMode=default MediBrick_Spirometer/Spirometer_Firmware_legacy
```

Startup loads the Spirometer's flash settings, enables the D6 flow supply, and starts the shared I²C bus. The ELVH uses the always-powered 3.3 V socket. In a flow-enabled mode it reads and caches the flow sensor's serial number, article number, and factory scale and offset before starting flow. The active conversion uses the SFM3300-D air constants of 120 counts/slm and an offset of 32768 counts. USB and BLE commands remain available if an I²C device is missing. The firmware queues a boot report for USB. Use `i` on either link to see the report, cached sensor information, and live status without interrupting acquisition. For a bench pause at startup, set `kSerialTriggerSeconds` in the sketch. [SFM3300-D driver API](https://github.com/uutzinger/arduino-i2c-sfm3000/blob/main/API.md)

## USB and BLE commands

Use **New Line** in the Arduino Serial Monitor. The default UART rate is 500000 baud and native USB CDC ignores it. BLE is off by default. Send `LB` via USB and subscribe to Nordic UART Service notifications on **MediBrickSpirometer** in SerialUI or another BLE client. Both links accept CR, LF, or CRLF, with up to 127 characters of printable ASCII or tabs. Replies return on the link that sent the command. Operational logs are queued on USB as comment lines.

| Command | Function |
| --- | --- |
| `?` / `s` / `i` | Show help, current settings, or startup and live status with sensor identification. |
| `m` / `m1` / `m2` / `m3` | Show the mode or select and start pressure only, flow only, or flow and pressure. `m3` is the default. |
| `>` / `<` / `.` | Start, pause, or toggle acquisition in the selected mode. Send `>` to retry a failed start or an unresponsive sensor. Battery polling and commands continue while paused. |
| `B` / `B0` / `B1` | Show, turn off, or turn on the D6 flow supply. |
| `A` / `A0` / `A1` | Show the current state or select whether acquisition starts at next boot. Save with `Ps`. |
| `z` | Toggle CSV reporting on the selected links. Reporting starts off at every boot. |
| `zS` / `zs`, `zB` / `zb`, `zA` / `za` | Enable or disable USB, BLE, or both for CSV reporting. |
| `Ps` / `Pl` / `Pd` / `Pc` | Save, load, show, or clear the flash settings. |
| `Pr` / `Pr1` | Apply the defaults. Send `Ps` to save them. |
| `LB` / `Lb` / `Lbs` | Start BLE advertising, stop BLE, or show BLESerial statistics. |
| `Ln<name>` | Set the advertised name for the next BLE start, up to 24 printable ASCII characters. |
| `Lm0`–`Lm3` | Select Fast, LowPower, LongRange, or Balanced. Changing mode restarts an active BLE link. |
| `Lt<dBm>` / `Lta` | Request BLE transmit power from −24 to +9 dBm or restore the mode default. |
| `La<n>` | Report every nth row, from 1 to 255. With fresh flow or pressure data, the default base rate is 25 rows/s. |
| `Ls<baud>` | Set the host UART rate for next boot, from 9600 to 2000000 baud. |
| `Li` / `LI` | Set the shared I²C bus to 100 kHz or 400 kHz. The default is 100 kHz. |
| `Q` | Show the ELVH configuration, live pressure and temperature, and read diagnostics. |
| `Qa<address>` | Set the ELVH's expected 7-bit I²C address. For example, `Qa0x28` selects the default. |
| `Qt<A-D>` | Select the ELVH factory transfer function used to decode pressure. `QtA` selects the default. |
| `V` / `V1` | Show volume status and results, or arm a new breath capture in `m2` or `m3`. |
| `V0` / `Vz` | Finish the current capture and hold the result, or clear the capture and result. |
| `Vc<factor>` | Set the volume correction factor used for the live or held result. `Vc1` selects the default. Save with `Ps`. |
| `l<0–5>` | Set the diagnostic log level from debug through none. |
| `x` | Reboot. |

`B0` stops flow polling and interrupts an active volume capture. Pressure can continue on its own 3.3 V supply. `B1` restarts flow if acquisition is active in `m2` or `m3`. The firmware turns the flow supply on again at the next boot or wake.

The pressure defaults are address `0x28`, transfer function A (10–90%), and −100 to +100 mbar. `Qa` and `Qt` change which address the firmware reads and how it converts the result. These commands apply to the firmware's configuration. They leave the factory-programmed sensor settings and calibrated range as supplied. In an active pressure mode, an unsuccessful probe leaves the previous pressure configuration in use. You can pause with `<` to stage the settings before connecting a sensor. Use `Ps` to save, `Pd` to inspect the saved settings, and `Pr` to load the defaults. Older saved settings retain their existing values and start with `m3` and volume correction factor `1.0`. [ELVH ordering codes and transfer curves](https://github.com/uutzinger/UUtzinger_ELVH/blob/main/API.md#elvh-part-number-lookup)

With the defaults, send `zS` for USB CSV. Send `zA` after subscribing on BLE to stream to both links. Each link receives the header when reporting starts and keeps its own queue and drop count. Battery readings update about every five seconds. A disabled or unavailable sensor produces a `0` in its validity field and blank measurement values. If acquisition is requested and neither selected sensor has fresh samples, the base rate falls to one row per second.

```text
# time_ms,battery_valid,battery_v,battery_pct,battery_pct_per_hour,flow_valid,flow_time_us,flow_slm,pressure_valid,pressure_time_us,pressure_mbar,mode,volume_state,inhaled_std_l,exhaled_std_l,tidal_std_l,tidal_corrected_l,volume_factor
```

`time_ms` is the row time. `flow_time_us` and `pressure_time_us` are the host timestamps for the individual I²C reads. All are measured from boot. The 32-bit microsecond counter wraps about every 71.6 minutes. `flow_slm` is signed air flow in standard liters per minute and `pressure_mbar` is signed differential pressure in mbar. The main loop requests flow at intervals of at least 500 µs and pressure at intervals of at least 10 ms. Sensor, OLED, and battery transfers share the bus and can extend those intervals. `i` reports the largest flow poll gap observed since acquisition started.

## Breath volume

1. Select `m2` or `m3`, then send `V1` to arm one capture. `V1` starts acquisition in the selected mode if paused. Capture begins at an absolute flow of 0.5 slm.
2. Wait for flow to remain within ±0.3 slm for 800 ms, or send `V0` to finish manually. Send `V` to read the held result, `V1` to take another measurement, or `Vz` to clear it.
3. For calibration, capture a known reference volume. Divide the reference volume in liters by the measured standard tidal volume from the completed capture and enter the result with `Vc<factor>`. The standard-liter totals stay available. Send `Ps` to save the factor and mode.

The firmware integrates each valid, timestamped flow sample using trapezoids, splits sign changes at the interpolated zero crossing, and treats flow within ±0.1 slm as zero. The original Spirometer convention counts negative flow as inhale and positive flow as exhale. Verify the sign with your installed orientation. Tidal volume is the larger directional total for the capture. A sample gap greater than 20 ms, pausing acquisition, or switching to pressure-only marks an in-progress capture as `interrupted` and holds the partial result. The CSV includes the capture state and leaves volume fields blank until integration starts. `La` changes the CSV output rate. Integration uses the full stream of valid flow samples.

## Display and sleep

Tap D12 to switch between the measurement and battery pages. The measurement page shows the selected mode or the live or held volume result. The battery page shows charge, voltage, and charge or discharge trend. Hold the button for two seconds and release to sleep. Press D12 again to wake. Sleep shuts down BLE and the OLED and holds boost enable low. Wake runs the startup sequence and restores saved settings. [ESP32-S3 external wakeup](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/system/sleep_modes.html#external-wakeup-ext0)
