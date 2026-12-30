# MediBrick Activity v2 Firmware

The firmware uses BMI323 and BMM350 data-ready interrupts to update Fusion on the Adafruit Feather ESP32-S3. It also reads BMP581 pressure and temperature from a separate data-ready interrupt on the same I²C bus. The MAX-M10S uses UART1. Its startup power follows the saved GNSS and autostart settings, with GNSS off in the factory profile. USB and BLE Serial provide status, commands, and timestamped CSV telemetry. D12 controls deep sleep and wake.

Version v0.1.1 adopts the shared Status and Battery layouts and sends changed OLED regions between sensor reads.

## Installation

1. Install or update the Activity libraries using the root [Bash](../../../install_libraries.sh) or [PowerShell](../../../install_libraries.ps1) installer. Both Feather ESP32-S3 variants compile with Arduino ESP32 core 4.0.0, UUtzinger_BLESerial 2.2.0, and NimBLE-Arduino 2.6.0. The installers use those BLE library releases as minimum versions in their 2.x series. Keep a single copy of each library in the Arduino sketchbook. The BMI323 library must provide `defaultSampling()` and `setSampling(const Sampling&)`. Update `UUtzinger_Fusion` to a checkout that includes the magnetic alignment API `magCalibration.apply(raw, sensorToBody)`. Calibration sites use XYZgeomag 2.1.0 with WMM2025.
2. Open [Activity_Firmware.ino](Activity_Firmware.ino) in the Arduino IDE. Select **Adafruit Feather ESP32-S3 No PSRAM** for the 8 MB No PSRAM board, or **Adafruit Feather ESP32-S3 2MB PSRAM** if that is the board you have. Under **Tools**, set **USB Mode** to **Hardware CDC and JTAG**, **USB CDC On Boot** to **Enabled**, and **Upload Mode** to **UART0 / Hardware CDC**.
3. Wire BMI323 INT1 to D5, BMM350 INT to D6, and BMP581 data-ready to D9. See the [board pin map](../Specifications.md) for I²C and power. Connect the Feather over USB, select its port, and upload the sketch.

To compile for the No PSRAM board, run this command from the Software repository root.

```sh
arduino-cli compile --fqbn esp32:esp32:adafruit_feather_esp32s3_nopsram:USBMode=hwcdc,CDCOnBoot=cdc,UploadMode=default MediBrick_Activity/v2/Activity_Firmware
```

For the 2 MB PSRAM board, use `adafruit_feather_esp32s3` as the board ID in the FQBN.

When updating an existing board, match its current **Partition Scheme** so its settings and calibration storage remain accessible. The bench-tested 8 MB No PSRAM Feather uses **Default (3MB APP/1.5MB SPIFFS)**. For that layout, add `,PartitionScheme=default_8MB` to the No PSRAM FQBN above. Send `i` and `Pd` after uploading to confirm the expected boot profile and saved settings.

## Usage

Open the Arduino Serial Monitor and select **New Line**. The default host serial setting is 500000 baud. Native USB CDC ignores the baud rate. Type a command and press Enter.

USB and BLE accept CR, LF, or CRLF as a command terminator. Commands can contain up to 191 characters of printable ASCII or tabs. The firmware discards an invalid or oversized command through its terminator and reports the error on the link that sent it.

With autostart enabled, the firmware starts the selected I²C sensors without waiting for a terminal. It queues the boot report for USB at info level and keeps a copy available through `i` on USB or BLE at every level. For a bench pause, set `kSerialTriggerSeconds` in the sketch to a positive number. Press Enter to start early.

Keep the brick still during Fusion startup. The default profile uses BMI323 at 100 Hz, BMM350 at 25 Hz, and identity calibration. With magnetic input enabled, Fusion uses the latest magnetic sample at or before each fresh IMU pair, up to 80 ms old at the default rate. Enter measured coefficients with the [Fusion commands](#fusion-and-sensor-calibration).

### Commands

| Command | Function |
|---|---|
| `?` | Show the grouped command help and firmware version. |
| `s` | Show live run state, engineering settings, and nominal USB and BLE sensor row rates. The settings lines include commands you can copy. |
| `i` | Show the boot report, heap and CPU diagnostics, and current sensor, Fusion, GNSS, USB, and BLE status. |
| `m` / `m0`–`m7` | Show the current measurement mode or select one from the table below. |
| `>` / `<` / `.` | Start, stop, or toggle measurement in the selected mode. |
| `A` / `A0` / `A1` | Show the measurement status or set boot autostart off or on. Save with `Ps`. |
| `z` | Toggle telemetry on the selected links. Reporting starts off. |
| `H` | Show the configured sensor and GNSS field headers on the issuing link, even when acquisition or telemetry is stopped. |
| `zS` / `zs` | Turn USB telemetry on / off. |
| `zB` / `zb` | Turn BLE telemetry on / off. |
| `zA` / `za` | Turn telemetry on / off for both links. |
| `x` | Reboot. |
| `Ps`, `Pl`, `Pd` | Save settings to ESP32 flash, load and apply saved settings, or display the saved settings. |
| `Pc` | Clear the saved settings. The running profile stays active until you change it or reboot. |
| `Pr` | Apply the board defaults. Send `Ps` if you want to save them. |

### Measurement modes

| Mode | Sources |
|---|---|
| `m0` | Off. Commands and link settings remain accessible. |
| `m1` | Body Sensors. BMI323 specific force and angular rate, plus BMM350 magnetic field. |
| `m2` | Body Sensors and BMP581 pressure. This is the default. |
| `m3` | MAX-M10S GNSS only. |
| `m4` | Body Sensors, BMP581 pressure, and MAX-M10S GNSS. |
| `m5` | Fusion Euler angles and flags, plus NED residual acceleration. |
| `m6` | Fusion output and BMP581 pressure. |
| `m7` | Fusion output, BMP581 pressure, and MAX-M10S GNSS. |

Selecting `m1`–`m7` starts that mode. `<` pauses acquisition and requests GNSS power-off while keeping the selected mode. `>` resumes it, and `.` toggles it. Fusion runs in `m5`–`m7`. Allow it to converge after entering those modes from Body Sensors or resuming after a stop. The BMP581 enters standby when disabled. BMI323 and BMM350 stay configured with data-ready output disabled while paused.

Telemetry uses a separate switch. `z` and the link-specific `z` commands control output while acquisition can continue. A measurement stop leaves the output selection intact so streaming can resume with the selected mode. Queued records can finish draining after a stop.

The factory default is `m2` with `A1` and GNSS off. Selecting `m3`, `m4`, or `m7` enables GNSS. Selecting another mode disables it. Use `G1` or `G0` to override that choice and `Ps` to save the mode, GNSS choice, and autostart setting. With `A1`, reboot and D12 wake start the selected mode and power GNSS if enabled. With `A0`, acquisition waits for `>`, which uses the profile's GNSS choice. A saved `m0` stays stopped on boot, wake, and `Pl` even if the profile has `G1`. You can still use `G1` for a manual GNSS check in `m0`. A stop with `<` powers GNSS off for the current session and retains the profile's choice.

`Pl` applies the loaded profile while preserving whether acquisition was running when the loaded mode supports it. If the local configuration or GNSS power request is rejected, the firmware restores the previous settings, run state, and reporting selection. If BLE needs to change, the issuing link gets a confirmation that the transition is pending. Check `i` for the live result and any rollback failure. `Ps` commits the complete versioned profile as one NVS record.

Older saved profiles from before `G1` and `G0` could be saved initially use the selected mode to decide whether GNSS starts. Send `G0` followed by `Ps` to keep GNSS off on future boots while retaining the other sensors in the selected mode.

`Pl` and `Pr` apply the selected profile to the current run state. A stopped session stays stopped. A running session applies the loaded GNSS choice. Older saved profiles retain their stored settings and inherit defaults for fields introduced later, including the Fusion settings.

### Diagnostics

The boot report records the profile used at startup, sensor addresses and setup results, and whether Fusion and BLE started. It keeps the failed setup operation if the firmware falls back from a saved sensor profile. The rest of the `i` reply shows live sample ages, requested and observed rates, interrupt and sample counts, read misses, last driver errors, and maximum I²C acquisition service time. The last driver error remains visible after the sensor recovers. GNSS reports the last failed UART probe or receiver setup step.

The firmware initializes the measurement sensors before probing the optional display and battery gauge. After a motion setup communication error, it probes the five expected I²C addresses and retries setup once. If none acknowledge, it restarts the I²C controller before retrying. `i` shows the last failure probe's actual clock, SDA and SCL levels, and raw Wire status at each address. Status `0` indicates an acknowledgment. A clock of `0 Hz` means the controller did not report an active clock. The combined BMI323/BMM350 setup result can indicate a single sensor failure. Send `Li` and then `>` to retry the selected Body Sensors or Fusion mode at 100 kHz without changing the saved profile.

`i` shows current free internal byte-addressable heap, its low-water mark since boot, and the largest free contiguous block. The largest block indicates how much room is available for a single allocation such as the calibration capture buffer. The allocator's low-water mark can reflect brief allocations between samples.

The main loop samples resources about twice per second. `i` reports the free-heap and largest-block ranges, average loop passes per second with its range, and each core's latest busy percentage with its range. The ranges use sample intervals ending within the last 10 seconds. A blocking operation such as calibration fitting or saving can lengthen a sample interval. CPU busy time is estimated from the change in each core's FreeRTOS idle-task runtime over the sample interval. Loop rate measures how often foreground services run. Battery current needs a separate measurement.

During acquisition, USB warnings identify I²C driver read errors, missed reads, and missing data-ready interrupts. Each sensor repeats an active warning at most every five seconds and reports recovery once after fresh samples resume and the fault has been quiet for one second.

The firmware queues background diagnostics on USB as `[INFO]`, `[WARN]`, or `[ERROR]` lines. They cover events such as sensor recovery, a BLE peer disconnect after a stalled transfer, and a subsystem that failed to start. The BLE library has its own USB diagnostic queue. Both queues preserve room for command replies, and `i` reports their dropped line counts.

The log levels are `l0` (debug), `l1` (info, the default), `l2` (warning), `l3` (error), `l4` (critical), and `l5` (none). Query replies begin with `[#] ` and always return on the issuing link, including when a requested reading is unavailable. Settings and action commands use the logger's severity labels and return their diagnostics on the same link. At `l2`, they report warnings and errors. At `l3`, they report errors only. At `l5`, they produce no diagnostic replies. Guided calibration prompts and requested data exports remain available at every level.

For example, at `l3` a successful `Qm1` or `Oc64` is silent. Send `Qm` or `Oc` to see the new value. An invalid setting produces an `[ERROR]` reply. `Pl` and `Pr` can load a different log level, which applies to subsequent commands.

### Bluetooth Serial

BLE is off by default. Send `LB` over USB, then connect to **MediBrickActivity** in SerialUI or another Nordic UART Service client and subscribe to notifications. The client can send the same line-based commands as USB. Replies, including `?` and `Lbs`, go to the link that received the command. The BLE connection uses the Stethoscope firmware's unpaired mode.

| Command | Function |
|---|---|
| `LB` / `Lb` | Start advertising / stop BLE. |
| `Lbn<name>` | Set the advertised name using printable ASCII. If it exceeds 21 characters, the firmware keeps the first 21 and shows the resulting name in a warning. The next radio start applies it. Use `Ps` to save it. Older saved names are shortened to 21 characters when loaded. |
| `Lbm0`–`Lbm3` | Select Fast, LowPower, LongRange, or Balanced respectively. Changing modes restarts a running radio. Selecting the current mode keeps the connection. |
| `Lbp<dBm>` / `Lbpd` | Request transmit power from −24 to +9 dBm, or restore the mode default. Restoring the default from a manual power setting restarts a running radio. |
| `Lss` / `Lbs` | Show firmware queue depth, sensor, GNSS, and reply drops, and pre-enqueue formatting failures. `Lss` also shows USB presence, reader readiness, and detach queue resets. `Lbs` includes subscription state and BLESerial statistics while the radio is running. |
| `Lsa` / `Lsa<n>`, `Lba` / `Lba<n>` | Show or set USB and BLE sensor decimation independently. Set `n` from 1 to 255. |
| `Lsr` / `Lbr` | Show nominal sensor rows per second and GNSS records per second for USB or BLE, based on the current acquisition mode and GNSS power request. |
| `Lsu` / `Lsu<bytes/s>`, `Lbu` / `Lbu<bytes/s>` | Show or set the payload throughput estimate for USB or BLE, from 500 to 4,000,000 bytes/s. Defaults are 200,000 and 30,000 bytes/s respectively. These estimates are planning values. The transport queues and link capacity determine delivery. |
| `Ls<baud>` | Set the host UART rate for the next boot, from 9600 to 2000000 baud. Save with `Ps` and reboot with `x` when using a UART bridge. |
| `Li` / `LI` | Set the shared I²C bus to 100 kHz / 400 kHz. Save with `Ps` to use the selected speed at boot. |
| `Lw0` / `Lw1` / `Lw2` | Use the default 2 ms panel and gauge I²C timeout, or override it with 1 ms or 2 ms for the current session. |
| `Lp` / `Lp0` / `Lp1` | Show, pause, or resume OLED I²C service for the current session. Battery polling stays active. |
| `Lir` | Restart the I²C controller at the selected clock, check and restore peripherals, and report the released line levels. Send `i` for the controller result and peripheral status. |
| `Lq` / `Lq0` / `Lq1` / `Lqd` | Show the data-ready wait, turn it off or on for the current session, or restore the mode default. |
| `l` / `l<0–5>` | Show or set the diagnostic log level from debug through none. |

The defaults are Balanced mode, automatic transmit power, and one sensor row per four eligible samples on each link. Send `Ps` to save the radio state, name, mode, power, log level, both decimation factors and throughput estimates, selected telemetry links, host UART rate, and I²C clock. After reboot you can start streaming with `z`.

Unsubscribing or disconnecting discards that subscription's partial commands and queued replies and telemetry. If notification bytes may still be in the controller when the client unsubscribes, the firmware disconnects the peer. Five seconds of queued BLE output with no notification submission progress also triggers peer disconnect. The BLE host stays active in both cases. Reconnect and subscribe to resume output. Acquisition and USB service continue during recovery.

Explicit stop, radio restart, reboot, and manual sleep allow up to one second for output on the issuing link to drain. A connected BLE peer then gets up to 1.5 seconds to disconnect before the firmware cancels the transition. The live BLE mode and power setting remain visible, and the firmware continues asking the unresponsive peer to close. A live profile can apply its acquisition and non-radio settings before a radio transition fails. Check `i` or `Lbs` for the live radio state and last transition failure. If NimBLE remains initialized after shutdown, the firmware requires a USB reboot before another BLE start or manual sleep attempt.

Use `Lsa` and `Lba` to query or set the USB and BLE decimation factors independently. Loading an older profile copies its shared factor into each link in RAM and preserves its calibration and GNSS settings. `Pd` shows the migrated values. Send `Ps` to write the v15 profile.

Update older terminal scripts with these replacements.

| Retired spelling | Current spelling |
|---|---|
| `Ln<name>`, `Lm<n>`, `Lt<dBm>`, `Lta` | `Lbn<name>`, `Lbm<n>`, `Lbp<dBm>`, `Lbpd` |
| `Lr`, `Lc` / `Lc<n>` | `Lir`, `Oc` / `Oc<n>` |
| `La` / `La<n>` | Send `Lsa` and `Lba` to query both links, or `Lsa<n>` and `Lba<n>` to set both |
| `Ir<Hz>` | `R<Hz>` |
| `Fm0` / `Fm1`, `Fc0` / `Fc1` | `Fm` / `FM`, `Fc` / `FC` |
| `Pr1`, `FS` | `Pr`, `Fs` |

`Ls` affects UART bridges. Native USB CDC ignores the setting. The MAX-M10S remains on its separate 9600-baud UART. `Li` and `LI` select the clock for the sensors, battery gauge, and OLED between foreground reads. `i` shows the current selection, and `Pd` shows what is saved in flash.

The default panel and gauge timeout is 2 ms at both 100 kHz and 400 kHz. Use `Lw1` and `Lw2` to compare the timeouts at the same clock. Both overrides reserve the same interval before the next IMU sample. `i` shows the effective timeout and the I²C error counters. The IMU, magnetometer, and barometer use their existing timeout. Reboot or send `Lw0` to restore the default.

For a shared-bus bench comparison, use `Lp0` to suspend display updates and display retries. The display can retain its last frame while sensor acquisition and battery polling continue. If the bus is already stalled, send `Lir` after `Lp0`. `Lir` samples SDA and SCL with the controller detached, then reopens it and probes the expected addresses. It keeps the selected mode and cumulative counters. An acknowledgment confirms the address answered the probe. Use `i` to check whether registers are readable and samples are arriving. Send `Lp1` or reboot to resume OLED service.

`m0` lets the foreground loop block for one FreeRTOS tick when measurement and GNSS are off. In `m3`, the foreground uses the same wait while the GNSS task services its UART independently. Pending USB or BLE traffic, calibration export, reboot, and shutdown bypass the wait.

The data-ready wait defaults to enabled in `m1` and in `m2` with the Balanced barometer profile. It applies only at 100 kHz with BMI323 at 100 Hz, BMM350 at 25 Hz, and GNSS off. The mode default pauses the wait during calibration recording. Use `Lq1` to test the wait in `m5` and `m6`, with Quiet or Fast pressure sampling, or during calibration recording. Reboot or send `Lqd` to restore the mode default. `Ps` does not save the override.

The foreground waits for a sensor interrupt or a two-tick timeout when there are no pending sensor retries or connected-link bytes to service. The timeout keeps polling the button and servicing USB, BLE, and the panel between sensor events. The sensor interrupt timestamps still drive Fusion. `i` shows the wait state, whether it uses the mode default or a bench override, wake counts, and maximum latency from each sensor's data-ready edge to its first read attempt. `Lq0`, `Lq1`, and `Lqd` reset the wake counts and latency maxima. `Lq` only shows the setting.

### Engineering settings

| Command | Values |
|---|---|
| `I` / `M` | Show the magnitude and body XYZ components of the latest BMI323 acceleration and angular rate, or BMM350 magnetic field. |
| `R<Hz>` | Set the paired BMI323 rate to 25, 50, 100, 200, or 400 Hz. |
| `Ia<g>,<avg>,<mode>,<bw>` | Set accelerometer range to 2, 4, 8, or 16 g and select averaging, power mode, and bandwidth. |
| `Ig<dps>,<avg>,<mode>,<bw>` | Set gyro range to 125, 250, 500, 1000, or 2000 °/s and select averaging, power mode, and bandwidth. |
| `Mr<Hz>,<avg>` | Set BMM350 rate to 1.5625, 3.125, 6.25, 12.5, 25, 50, 100, 200, or 400 Hz and averaging to 1, 2, 4, or 8. |

For BMI323, use modes 3 (low power), 4 (normal), or 7 (high performance). Use bandwidth 2 for ODR/2 or 4 for ODR/4. Averaging choices are 1, 2, 4, 8, 16, 32, and 64. Low-power averaging must satisfy `ODR × averaging < 6400`. BMM350 averaging is limited to 1 at 400 Hz, 2 at 200 Hz, and 4 at 100 Hz.

The board defaults are `R100`, `Ia4,4,3,4`, `Ig500,4,3,4`, `Mr25,4`, and `Li` for 100 kHz I²C. Applying sensor settings briefly pauses acquisition and restarts Fusion. Keep the board still while Fusion reconverges. The firmware tries to restore the previous profile if a write or readback fails. At boot it retries a failed sensor with default sampling and keeps healthy sensors on their saved settings. If the magnetometer remains unavailable, the IMU can continue and Fusion can update from the remaining inputs. Check `i` for unavailable devices and fallback results. The selectable rates are for engineering tests. Start hardware bring-up at 100 kHz and compare `LI` at the same sample rates if the timing measurements justify trying 400 kHz.

Activity uses Hz for `R`. Stethoscope uses kHz for `R`. Sensor settings entered while acquisition is stopped take effect when the sensors start.

### Fusion and sensor calibration

In `m5`–`m7`, send `F` for the latest Euler angles (roll, pitch, yaw in degrees) and gravity-removed residual acceleration (magnitude and North, East, Down components in m/s²). The `F` snapshot includes acceleration regardless of the `T0`/`T1` streaming setting. Send `Fs` for the Fusion settings or `i` to see the current magnetic feedback state. These commands work over USB or BLE.

| Command | Function and default |
|---|---|
| `Fm` / `FM` | Disable / enable magnetic input to Fusion. Default `FM`. With `Fm`, yaw is relative and can drift. BMM350 readings remain available through `M` and the Body Sensors stream. |
| `Fc` / `FC` | Bypass / apply the entered calibration coefficients to Body Sensors measurements and Fusion inputs. Default `FC`. The coefficients are retained when bypassed. Board axis mapping stays active in both sets of modes, and the filter still estimates gyro bias in Fusion modes. |
| `Fao<x,y,z>` | Accelerometer offset in g. Default `0,0,0`. |
| `Fas<x,y,z>` | Accelerometer sensitivity multipliers. Default `1,1,1`. |
| `Fgr<m/s²>` | Local gravity used by Fusion for subtraction and stillness detection. Default `9.80665` m/s². Save it with `Ps`. |
| `Fgo<x,y,z>` | Gyro offset in degrees per second. Default `0,0,0`. |
| `Fgs<x,y,z>` | Gyro sensitivity multipliers. Default `1,1,1`. |
| `Fmo<x,y,z>` | Magnetometer hard-iron offset in µT. Default `0,0,0`. |
| `Fms<x,y,z>` | Magnetometer sensitivity multipliers. Default `1,1,1`. |
| `Fmm<xx,xy,xz,yx,yy,yz,zx,zy,zz>` | Row-major magnetic correction matrix for soft-iron and cross-axis terms. Default `1,0,0,0,1,0,0,0,1`. |
| `Fmr<xx,xy,xz,yx,yy,yz,zx,zy,zz>` | Row-major residual magnetic alignment rotation from nominal body axes to IMU-aligned body axes. Requires orthonormal rows and determinant +1. Default `1,0,0,0,1,0,0,0,1`. |

Enter offsets, sensitivity, and `Fmm` in native X, Y, Z axes. The magnetic path subtracts the offset, applies sensitivity and `Fmm`, then applies the board's nominal magnetic axis map and the body-frame `Fmr` rotation. The accelerometer and gyro use their shared nominal board map after offset and sensitivity correction. If your magnetic fit supplies a matrix that already includes axis scaling, enter it with `Fmm` and leave `Fms1,1,1`.

Applying a calibration change while the sensors are running restarts acquisition. In a Fusion mode, keep the brick still while the filter settles again. Use `Ps` to save both toggles and all calibration values, including `Fmr`. Use `Pl` to reload or `Pd` to view the saved settings. Profiles from before `Fmr` was introduced retain their stored coefficients and get an identity alignment matrix. `Pr` restores the full default profile in RAM.

### Motion

| Command | Function |
|---|---|
| `T` | Show pose (roll, pitch, yaw in degrees), world-frame residual acceleration and angular rate with their magnitudes, velocity, relative position, and the firmware's moving or not-moving state. World-frame vectors use North, East, Down (NED) order. |
| `T0` / `T1` | Disable / enable the NED velocity and relative position columns in the Fusion streams (`m5`–`m7`). Default `T0`. Use `Ps` to save the choice. |
| `Tz` | Zero velocity and relative position and clear the motion integrator's history and learned motion corrections. The Fusion attitude is retained. |
| `Ts` / `Ts<g>,<deg/s>,<ms>` | Show or set the residual acceleration magnitude in g, gyro magnitude in degrees per second, and quiet time in milliseconds. Defaults are `Ts0.06,3,250`. Use `Ps` to save. |

The `T` and `Tz` commands require an active Fusion mode. The `T` angular-rate vector is the latest BMI323 gyro reading rotated from body to world axes using the Fusion pose. Motion estimates are short-term inertial estimates and can drift. The GNSS receiver provides independent position and ground speed.

Either threshold being exceeded marks the brick as moving. The quiet time is measured from the latest sample that exceeded either threshold. These settings take effect immediately, and older saved profiles use the defaults. The detector uses gravity-removed acceleration and the calibrated gyro reading before Fusion's automatic gyro-bias correction. The learned gyro bias starts at zero after reboot. A saved manual gyro offset (`Fgo`) still applies when calibration is enabled.

### Calibration data capture

Start `m1` or another Body Sensors or Fusion mode. Hold the brick **TOP up with FRONT pointing away from you**, then send `C1`. Follow the turn and hold prompts for two minutes. The OLED shows the step and countdown when connected. The command link receives the prompts, and `C` repeats the current prompt, remaining time, and pair count over USB or BLE.

| Command | Action |
|---|---|
| `C1` | Start a 120-second capture using the configured site if present. Otherwise use gravity from a fresh 3D GNSS fix or the current `Fgr` setting. |
| `C` | Show capture progress or the last capture's save status, fit diagnostics, and candidate coefficients. |
| `Cl[<latitude>,<longitude>[,<height>[,<year>]]]` | Show the calibration site and reference values, or set the site by supplying coordinates. Use `Cl0` to clear it and `Ps` to save changes. Latitude and longitude are decimal degrees, east positive. Height defaults to 0 m above the WGS‑84 ellipsoid and decimal year defaults to 2025.0. |
| `Ce` | Export the latest capture over USB between `# CALIBRATION CSV BEGIN` and `# CALIBRATION CSV END`. Regular USB telemetry pauses during export. |
| `Cw` | Retry saving a completed capture held in RAM. |
| `C0` | Cancel or discard the capture in RAM. |

The capture uses up to 96,000 bytes of RAM for 3,000 pairs. It records up to 25 pairs per second, using a distinct, fresh magnetic sample at or before the matching accelerometer sample. Both timestamps use the same 32-bit microsecond clock and a pair can straddle its wrap. Readings use the sensor drivers' native axes, with factory compensation active, before user calibration and board remapping.

```csv
acc_time_us,ax_g,ay_g,az_g,mag_time_us,mx_uT,my_uT,mz_uT
```

After capture, the firmware saves `/activity-calibration.csv` to FFat or SPIFFS if available. The previous saved capture is kept as `/activity-calibration.prev`. Saving can initialize an entirely erased filesystem partition. `Ce` leaves an erased partition untouched and reports that calibration storage is blank. A mounted filesystem without a capture reports that there is no saved capture. Both replies direct you to `C1`. A missing partition or a nonblank filesystem that cannot be mounted gets a separate error. If saving fails, the completed capture stays in RAM until discarded or powered off, and `Ce` can export it directly. The CSV retains all recorded pairs, including turns.

#### Calibration site

An example site is `Cl34.0,-112.0,500,2026.95`. The firmware stores the site inputs in NVS and recomputes the reference values from those inputs after reboot. The site report displays normal gravity, total magnetic field, North/East/Down components, declination, and inclination. WMM2025 accepts decimal years from 2025.0 through 2030.0. Enter a year near the date of the capture for a more representative field estimate.

`C1` uses the site for both sensors and holds those reference values for the duration of the capture. Setting a site does not apply candidate calibration coefficients or change the heading reference.

##### Gravity and magnetic field model references

- **WGS‑84 normal gravity.** `UUtzinger_Motion::gravityAt()` uses Somigliana’s formula on the reference ellipsoid and a second-order correction for ellipsoid height. The accelerometer fit uses the result as its gravity target. [NGA WGS‑84 standard, sections 4.2 and 4.3](https://earth-info.nga.mil/index.php?action=wgs84&dir=wgs84), [AHRS formula and height correction](https://ahrs.readthedocs.io/en/latest/geodesy/wgs84.html)
- **World Magnetic Model 2025 (WMM2025).** XYZgeomag evaluates the model at the site’s geodetic latitude, longitude, ellipsoid height, and decimal year. The magnetometer fit uses the predicted total field strength to set its overall gain. [NOAA and BGS WMM2025 technical report](https://doi.org/10.25923/prbc-s316), [NOAA coefficients and test values](https://www.ncei.noaa.gov/products/world-magnetic-model), [XYZgeomag implementation](https://github.com/nhz2/XYZgeomag)

#### Accelerometer pose selection

After recording, the firmware prepares native-axis averages for the accelerometer fit. It skips the turns and the first second of each hold, then checks one-second windows. A window needs at least 10 readings spanning at least 0.6 seconds, with no gap over 0.2 seconds. The XYZ vector must stay within 0.015 g RMS and 0.035 g peak of its own mean. This measures how steady the brick is without assuming its raw acceleration magnitude is already calibrated to 1 g. A steady external acceleration can pass this check, so keep the brick stationary during holds.

The firmware retains the quietest window from each hold and merges directions within 10° of an already selected direction, keeping the quieter pose. The completion message and `C` show steady holds, distinct poses, and how many of the six signed accelerometer axes have a selected pose within 30°. The averages, their timestamps, RMS, and sample counts stay in RAM for the current session.

The diagonal accelerometer fit needs at least six independent pose averages. It uses one row per pose with the features `x², y², z², x, y, z`, where XYZ are relative to the mean of the selected poses. Completing the square gives the three native offsets and the three sensitivity multipliers. The corrected magnitude targets local gravity, expressed in standard g units by dividing m/s² by 9.80665. The fit reports RMS and peak errors relative to that target.

The gravity reference is chosen when capture starts. The report gives the reference source and prints candidate `Fao`, `Fas`, and `Fgr` commands. Enter all three when accepting the accelerometer fit so that its gains and Fusion's gravity subtraction use the same reference.

#### Magnetometer fitting pipeline

The magnetometer fit takes all fresh, distinct, finite recorded fields, including samples from turns. A future driver clipping flag can exclude saturated samples at fit input. The current recording has no such flag.

The magnetic fit uses the full ellipsoid with nine coefficients, including the `2xy, 2xz, 2yz` cross terms. The first pass gives every sample equal weight. For the second pass, the code downweights large deviations from the median corrected-magnitude residual. The initial cutoff is three robust standard deviations with a floor of 2% of the fitted field magnitude. An outlier run spanning a second flags the capture for review. The result tracks corrected-direction octants from the inliers and RMS and peak radial residuals across the full recording.

The magnetic fit produces a native hard-iron offset and a symmetric soft-iron matrix. Without a site, the correction matrix has determinant one and the firmware reports the resulting field magnitude. With a site, one uniform gain scales the fitted field to the WMM2025 magnitude after the robust fit. The report includes the field before that scaling for comparison. WMM predicts the regional field, so a difference can also reflect nearby magnetic material. The proposed commands are `Fmo`, `Fms1,1,1`, and `Fmm`. The magnetometer-to-IMU alignment is handled separately by `Fmr`.

#### Incremental QR and fit review

Both fits run at capture completion before the raw CSV is saved. Each pass fits the algebraic ellipsoid equation by applying Givens rotations to one incoming row at a time. The solver keeps the upper triangular factor and the transformed right-hand side. The factor uses fixed space for six or nine coefficients regardless of capture length. The magnetic refit uses the raw rows already in RAM and temporary storage for the median residual calculation. See [Gentleman, section 2](https://pages.stat.wisc.edu/~bwu62/771/gentleman1973.pdf#page=2) for the row update used here.

The firmware checks rank and rejects fits with an infinity-norm condition number above 10,000 for the triangular factor. It also rejects quadratic forms that fail to describe an ellipsoid. Inspect the coverage and corrected-magnitude residuals before entering the candidate commands. To enter a reviewed command, omit its leading `#` and space. Enable the resulting calibration with `FC` and save with `Ps` when ready.

#### Label the enclosure

![Two views of the Activity enclosure. The front-left view shows TOP −Z, FRONT +X, and LEFT −Y. The rear-right underside view shows BOTTOM +Z, BACK −X, and RIGHT +Y. The blue arrow points forward.](images/calibration-box-faces-ned.png)

Imagine sitting on **TOP −Z** and facing the blue arrow toward **FRONT +X**. **RIGHT +Y** is on your right, **LEFT −Y** is on your left, and **BOTTOM +Z** is down. With the brick level and facing north, these body axes line up with North, East, and Down. As the brick turns, its face labels stay fixed to the enclosure.

Draw a **FRONT +X** arrow on **TOP −Z** and label all six faces so you can identify them while the brick is sideways or upside down. The OLED can be on any face. With the brick stationary and TOP up, `I` should show approximately −1 g on body Z. With FRONT up, it should show approximately +1 g on body X. With RIGHT up, it should show approximately +1 g on body Y. Use these readings to confirm the markings on the assembled brick.

#### Guided two-minute rotation sequence

Keep the brick in roughly the same place. Hold the starting pose for the full first 10 seconds. In each later step, rotate smoothly for the first five seconds, then hold still for the next five. The angles are approximate. FRONT, BACK, RIGHT, and LEFT refer to the labeled faces of the brick. If you fall behind, resume at the current prompt.

| Time remaining | Turn and hold |
|---|---|
| 120–110 s | Hold the starting pose. |
| 110–100 s | Keep TOP up. Turn 90° clockwise as viewed from above. |
| 100–90 s | Keep TOP up. Turn another 90° clockwise. |
| 90–80 s | Lift the front-right corner about 45°. |
| 80–70 s | Tip the brick so FRONT faces straight up. |
| 70–60 s | Continue the same rotation until BOTTOM faces up. |
| 60–50 s | Continue until BACK faces up. |
| 50–40 s | Continue until TOP faces up again. |
| 40–30 s | Roll the brick so RIGHT faces up. |
| 30–20 s | Continue the same roll until BOTTOM faces up. |
| 20–10 s | Continue until LEFT faces up. |
| 10–0 s | Return TOP up, then lift the back-left corner about 45°. |

### Barometer

The BMP581 samples pressure and die temperature in the active barometer modes. The chip compensates pressure using its die temperature and the firmware reports both readings. Pressure is reported in mbar, numerically equal to hPa. Altitude is standard-atmosphere pressure altitude in metres, using 1013.25 mbar as the default sea-level reference. Local weather affects the estimate.

| Command | Function |
|---|---|
| `Q` | Show the latest pressure, altitude, die temperature, and reference mode. Samples are available in running modes `m2`, `m4`, `m6`, and `m7`. |
| `Qm` | Show the selected BMP581 profile, sample rate, oversampling, and pressure filter. |
| `Qm0` / `Qm1` / `Qm2` | Select Balanced, Quiet, or Fast. Use `Ps` to save the selection. |
| `Qz` | Clear the zero reference and show absolute pressure and pressure altitude above the selected sea-level reference. |
| `QZ` | Use the latest fresh pressure as the zero point. Report the change in pressure and the change in pressure altitude from that point. Decreasing pressure gives a negative pressure change and positive height change. |
| `Qp<mbar>` | Set the sea-level reference for altitude, for example `Qp1013.25` for standard pressure. |

On reboot the readout returns to absolute mode and the standard sea-level reference.

#### BMP581 profiles

| Profile | Output rate | Pressure OSR | Temperature OSR | Pressure IIR | Use |
|---|---:|---:|---:|---|---|
| `Qm0` Balanced | 25 Hz | 8× | 1× | Off | Default. Same settings as earlier firmware. |
| `Qm1` Quiet | 10 Hz | 64× | 4× | Coefficient 3 | Lower noise for steady altitude and small height changes. |
| `Qm2` Fast | 50 Hz | 4× | 1× | Off | Faster response to pressure changes, with more I²C traffic and more noise per reading. |

The output data rate controls how often the BMP581 produces a new sample. Oversampling (OSR) lowers conversion noise at the cost of a longer conversion. The pressure IIR filter smooths successive samples. Quiet takes about 0.8 seconds to reach 90% of a pressure step. Temperature filtering is off in all three profiles. The sensor runs in Normal mode during acquisition and enters Standby when stopped. Firmware checks the effective pressure and temperature OSR and the rate-valid flag before accepting readings. [Bosch BMP581 datasheet, sections 4.3 and 4.4](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp581-ds004.pdf#page=16)

Older saved settings load with Balanced. If the barometer is running, a profile change briefly pauses foreground acquisition while it restarts the BMP581. If the requested profile fails to start, the firmware attempts to restore the previous one. If the barometer is idle, the selection takes effect the next time it starts. The `i` command shows the selected profile, observed sample rate, and I²C read errors.

The combined USB and BLE streams still follow the IMU reporting rate. At the default 25 rows/s, Quiet may repeat a pressure timestamp across several rows and Fast may skip pressure samples between rows. Use the barometer timestamp to identify distinct samples.

### MAX-M10S GNSS

The saved GNSS and autostart settings determine whether firmware requests GNSS power at boot or D12 wake. The receiver rail is supplied from the Feather's battery input, so keep the battery connected when testing GNSS over USB. Attach the antenna before enabling GNSS. The Feather drives active-high `GNSS_EN` on D10, waits 500 ms for the rail, and opens UART1 at 9600 baud with Feather RX on GPIO38 and TX on GPIO39. The default UBX NAV-PVT rate is 1 Hz. The GNSS worker applies receiver settings to RAM and handles retries separately from I²C acquisition.

| Command | Function |
|---|---|
| `G` | Show the latest fresh `[#] GNSS` record. If no fresh record is available, show a status message. |
| `Gs` | Show power, receiver and fix state, NAV-PVT data age, requested and configured rates, and observed samples per second. Firmware version appears when available. |
| `Gr<Hz>` | Request a NAV-PVT update rate of 1, 2, or 3 Hz. For example, `Gr2` requests 2 Hz. Applies while running or at the next GNSS start if off. Use `Ps` to save the preference. |
| `G1` | Request GNSS power on. Save with `Ps` for autostart. |
| `G0` | Request power off. The task closes UART1 and releases the signal pins before cutting the rail. Save with `Ps` to keep GNSS off at startup. |

An unresponsive receiver reports a communication retry. A receiver sending NAV-PVT without a valid position reports that it is acquiring. The firmware treats NAV-PVT as stale after three seconds. `x` requests GNSS shutdown before rebooting. Startup reapplies the saved profile.

### Display, battery, and sleep

The firmware supports an optional 128×32 SSD1306 OLED at `0x3C` and the Feather's onboard MAX17048 gauge at `0x36`. Connect the OLED to SDA, SCL, 3.3 V, and GND. USB and BLE remain available without a display or battery gauge. [Feather battery monitor](https://learn.adafruit.com/adafruit-esp32-s3-feather/battery-monitor-max17048) · [SSD1306 display interface](https://learn.adafruit.com/adafruit-oled-featherwing/pinouts)

Tap D12 to cycle through these pages in order. The firmware starts on Status.

| Page | Readings |
| --- | --- |
| Status | Measurement mode and run state, battery percentage, USB and BLE readiness, and sensor health. The last row shows barometer and GNSS status or a low-battery warning. |
| Pressure | BMP581 pressure in mbar, pressure altitude, and sensor temperature. Follows the absolute or zeroed reference selected with `Qz` or `QZ`. |
| Fusion | Roll, pitch, signed yaw, and magnetic heading from 0° to 359.9°. Heading appears after Fusion settles and uses a fresh magnetic sample. |
| GNSS | `LOCKED` with a fresh valid fix, latitude, longitude, mean-sea-level altitude, and satellites used. `UNLOCKED` when a position is unavailable, with receiver status underneath. Use `G1` to power on the receiver. |
| GNSS clock | UTC time (`hh:mm:ss`) centered in the top two text rows and date (`YYYY-MM-DD-Z`) centered in the bottom two. Shows `GNSS NO LOCK` without a fresh fix or `UTC UNAVAILABLE` if the receiver has a fix but has yet to validate UTC. |
| Battery | Charge percentage and a fillable battery icon, voltage, the signed percent-per-hour trend, and a low-battery warning. The left bar shows discharge and the right bar shows charge. |
| Accelerometer | Body-frame specific-force magnitude and XYZ components in g. |
| Gyroscope | Body-frame angular-rate magnitude and XYZ components in degrees per second. |
| Magnetometer | Body-frame magnetic-field magnitude and XYZ components in µT. |
| GNSS velocity | 3D speed (`V`), receiver speed accuracy (`sA`), and signed North, East, and Down velocities in m/s with a fresh valid fix. |

The OLED zero-pads roll, pitch, and yaw to three whole digits and one decimal. Accelerometer readings use two whole digits and three decimals. Gyroscope and magnetometer readings use four whole digits and two decimals. The XYZ components include a sign. An invalid value or a value outside its display field is shown as `---`.

Send `O` or `o` to turn the OLED on or off for the current session. The request takes effect in the next available panel service window, and battery-gauge polling continues. With `Lp0`, the OLED request waits until panel service resumes. The OLED starts on at boot and after deep-sleep wake.

Use `Oc` to show OLED contrast, or send a setting such as `Oc64` to dim the panel. The SSD1306 contrast range is 0–255, with lower values reducing the drive current for lit pixels. `Oc0` selects minimum contrast. The setting takes effect during panel service with the OLED on and is reapplied after OLED recovery. Send `Ps` to save it. Older profiles retain their other settings and use contrast 143. For battery-current comparisons, use the same OLED page and contrast. [SSD1306 contrast control](https://docs.sparkfun.com/SparkFun_Qwiic_OLED_1.3in/assets/board_files/SSD1306.pdf#page=36)

The `i` reply includes battery readings, panel I²C errors, maximum panel service time, and successfully sent OLED frame I²C bytes since boot.

If the OLED fails its startup probe or a transfer fails while running, the firmware retries address `0x3C` about once a second and redraws the screen after it responds. Recovery runs in the foreground I²C service window and pauses during sleep shutdown. Recovery messages are limited to one every 30 seconds. The `i` reply shows failed OLED probes and the last Wire probe status separately from display transfer errors.

The battery is sampled about every five seconds. The OLED checks for changed readings once a second, with immediate redraws on page changes and sleep prompts as the bus schedule allows. It uses cached sensor readings and sends only changed regions in bursts of up to 12 bytes after acquisition. Dense changes and OLED recovery can use a full refresh in the same bounded bursts. Display and battery traffic can be deferred when fast IMU sampling leaves too little time before the next data-ready edge.

Connect a momentary button between Feather **D12** and GND. Hold it for at least two seconds and release to enter deep sleep. The optional OLED prompts you to release the button. Press it again to wake on the Status page. The wake-button release leaves that page selected.

Before sleeping, the firmware stops BLE and waits for the GNSS task to close UART1 and switch off the main GNSS rail. If the BLE peer fails to disconnect within the grace period or GNSS shutdown times out, the firmware cancels manual sleep and logs the reason over USB. It puts initialized sensors into the states below and turns off the OLED when proceeding to sleep.

| Device | State during ESP32 deep sleep |
|---|---|
| BMI323 | Suspend with both accelerometer and gyroscope disabled. [Bosch BMI323 power modes](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi323-ds000.pdf#page=21) |
| BMM350 | Suspend through its PMU command register. [Bosch BMM350 power modes](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmm350-ds001.pdf#page=14) |
| BMP581 | Deep Standby. If verification fails, the firmware attempts ordinary Standby. [Bosch BMP581 power modes](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp581-ds004.pdf#page=16) |
| MAX17048 | Software Sleep. Fuel-gauge updates pause until wake. [MAX17048 sleep mode](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX17048-MAX17049.pdf#page=10) |
| SSD1306 OLED | Display off and internal charge pump disabled. |

The Feather holds the NeoPixel enable low in deep sleep. It releases the I²C controller and isolates SDA and SCL before holding the STEMMA QT enable low. An I²C release failure leaves STEMMA QT powered. `i` retains the peripheral shutdown and rail results across deep-sleep wake. If sleep is canceled after preparation, the firmware restores the rails and waits for them to settle before restarting I²C, restoring the session's OLED preference, and resuming the gauge and active measurement. After wake, the OLED starts on the Status page. Startup restores the active sensors and BLE according to the saved profile.

The ESP32-S3 holds D10 low through deep sleep, and startup reapplies the saved GNSS and autostart settings after wake. Activity v2 feeds the GNSS backup rail `V_BACKUP` from the battery through U3 independently of D10 so that the receiver can retain backup state. The backup domain and regulator can still draw standby current.

#### Automatic low-battery shutdown

The existing low-charge warning appears below 10% on the Status page. Automatic shutdown uses measured voltage. Two valid MAX17048 samples at or below **3.30 V**, at least five seconds apart, trigger a voltage recheck under the current load. If the recheck confirms low voltage, the firmware stops telemetry, shuts down the peripherals, and enters deep sleep. A BLE or GNSS shutdown timeout does not cancel low-battery sleep. D10 is held low to turn off the GNSS main rail. The saved profile is retained.

Startup checks voltage before starting the sensors, BLE, or GNSS. A detected gauge gets about 1.1 seconds to refresh after startup. A battery-only cold boot at or below **3.30 V** returns to sleep. After a low-battery sleep, D12 can start the saved profile once a fresh reading reaches **3.50 V**. Until then, the brick goes back to sleep without starting those loads. If D12 is held down when automatic shutdown occurs, the brick sleeps until release and checks voltage again. `i` reports the thresholds and whether USB power is sensed.

The stock board cannot sense USB power independently of serial traffic. Connect USB to charge and, if the brick is asleep, press D12 after the battery has charged to **3.50 V**. For an assembly with an active-high 3.3 V VBUS detector, configure its input in `ActivityBrickV2Board.h`. GPIO37 (Feather MI) is available if SPI MISO is unused. With the detector fitted, external power permits startup even while the battery is low. Press D12 or reset if the brick is already asleep. [Feather USB power and charging](https://learn.adafruit.com/adafruit-esp32-s3-feather/power-management) · [ESP32-S3 VBUS sensing](https://docs.espressif.com/projects/esp-usb/en/latest/esp32s3/usb_device.html)

The stock firmware relies on the MAX17048 for automatic shutdown. An ordinary cold boot can still load the saved profile if the gauge is unavailable. After a low-battery shutdown, a valid restart voltage is required to resume on battery power. Use a protected LiPo pack. Deep sleep still draws battery current, including any current on the GNSS backup rail. [Shared firmware shutdown requirements](../../../Frimware_Specifications.md#automatic-low-battery-shutdown)

### USB and BLE data output

Each link queues one row per four eligible samples by default, about 25 rows per second at 100 Hz. Body Sensors rows use the acquired samples directly. Fusion rows also require a successful filter update. For example, `Lsa4` and `Lba10` yield nominal rates of 25 and 10 sensor rows per second at 100 Hz while acquisition, averaging, Fusion, display updates, and the separate GNSS stream keep their own timing. Telemetry is header-free. Send `H` to see field names for the selected sensor mode, optional Fusion motion fields, and configured GNSS output. Select lines that begin with a numeric timestamp to parse sensor CSV. Query replies and diagnostics use bracketed prefixes such as `[#] ` and `[ERROR] `.

Hardware CDC preserves queued bytes when the host pauses reads. A USB detach confirmed for 100 ms discards the old USB queue and partial command, and closes any in-progress calibration export. Reconnect and send `Ce` to start a fresh export. Acquisition and BLE continue during either USB event. Firmware queue counters describe local drops. Use a host capture to measure delivery.

For a dual-link check, select `m4`, send `LB`, and subscribe to BLE notifications. Send `Lsa4`, `Lba10`, and `zA`. Use `Lsr` and `Lbr` for the nominal rates and `Lss` and `Lbs` for queue and drop counters. Compare those with the rows received by each client. Send `za` to stop both streams.

#### Streamed records by mode

The table lists sensor field groups in wire order. `T0` is the default. `T1` appends the listed groups to the same sensor row. GNSS is a separate record.

| Mode | Sensor row with `T0` | Appended with `T1` | Separate GNSS records by mode |
|---|---|---|---|
| `m0` Off | None | None | Off |
| `m1` Body Sensors | Time, IMU, magnetic field | None | Off |
| `m2` Body Sensors + Barometer | Time, IMU, magnetic field, barometer | None | Off |
| `m3` GNSS | None | None | On |
| `m4` Body Sensors + Barometer + GNSS | Time, IMU, magnetic field, barometer | None | On |
| `m5` Fusion | Time, Euler and flags, NED residual acceleration | NED velocity and position | Off |
| `m6` Fusion + Barometer | Time, Euler and flags, NED residual acceleration, barometer | NED velocity and position | Off |
| `m7` Fusion + Barometer + GNSS | Time, Euler and flags, NED residual acceleration, barometer | NED velocity and position | On |

The GNSS column shows the power choice made when selecting each mode. `G1` and `G0` override that choice and can be saved with `Ps`. Barometer columns are present in `m2`, `m4`, `m6`, and `m7`.

#### Sensor CSV fields

| Field group | CSV fields in order | Values |
|---|---|---|
| Time | `time_us` | BMI323 data-ready timestamp in microseconds since boot. The 32-bit counter wraps about every 71.6 minutes. |
| IMU | `a_mag_g,ax_g,ay_g,az_g,g_mag_dps,gx_dps,gy_dps,gz_dps` | Specific-force magnitude and components in g, then angular-rate magnitude and components in degrees per second. The body axes point forward, right, and down. Calibration is applied when enabled. |
| Magnetic field | `mag_time_us,m_mag_ut,mx_ut,my_ut,mz_ut` | BMM350 timestamp, field magnitude, and body-frame components in µT. The same sample can appear in multiple rows. All five fields are empty when no fresh magnetic sample matches the IMU timestamp. |
| Euler and flags | `roll_deg,pitch_deg,yaw_deg,moving,startup` | Euler angles in degrees, motion flag, and Fusion startup flag. |
| NED acceleration | `a_mag_mps2,aN_mps2,aE_mps2,aD_mps2` | Gravity-removed residual acceleration magnitude and North, East, Down components in m/s². |
| Barometer | `baro_time_us,baro_present,pressure_abs_mbar,pressure_mbar,altitude_m,baro_temp_c,baro_zeroed` | BMP581 timestamp, sample-present flag, absolute and selected pressure in mbar, pressure altitude in m, die temperature in °C, and zero-reference flag. Without a fresh sample, `baro_present`, the timestamp, and measurements are zero. |
| NED velocity and position | `v_mag_mps,vN_mps,vE_mps,vD_mps,p_mag_m,pN_m,pE_m,pD_m` | Inertial velocity magnitude and North, East, Down components in m/s, followed by relative position magnitude and North, East, Down components in m. |

Each magnitude is the Euclidean norm of the three reported components before rounding. For calibration checks, use the body-frame readings from `I` and `M` or their OLED pages. The body acceleration includes gravity and can be compared to the local gravity target. The residual NED acceleration should be near zero at rest.

USB and BLE have independent output queues. When one fills, the firmware drops whole new rows for that link. The `i` command reports the two links' drop counts separately from sensor misses and read errors.

#### GNSS CSV fields

While telemetry is enabled and the receiver is running, the selected links receive independent `# GNSS` records at the configured NAV-PVT rate, including while acquiring. The `G` command returns the same fields with a `[#] GNSS` prefix. When GNSS is configured, `H` includes the `[#] GNSS_FIELDS` line in the field order below.

| CSV fields in order | Values |
|---|---|
| `rx_us` | Feather timestamp in microseconds when it received NAV-PVT. |
| `fix_valid,fix_type,satellites` | Valid-fix flag, receiver fix type, and satellites used. |
| `utc` | UTC time if the receiver validates both date and time. |
| `lat_deg,lon_deg,alt_msl_m` | Latitude, longitude, and mean-sea-level altitude. |
| `speed_mps` | Receiver's horizontal ground speed in m/s. |
| `vel_mag_mps,vel_n_mps,vel_e_mps,vel_d_mps` | 3D speed computed as `sqrt(velN² + velE² + velD²)`, then the signed North, East, and Down velocities. All four are in m/s. |
| `hacc_m,vacc_m,sacc_mps` | Receiver estimates for horizontal and vertical position accuracy in m and speed accuracy in m/s. |

Position, speed, velocity, and accuracy fields are empty until a valid fix is available. The `i` command reports dropped GNSS records separately from IMU rows.

For separate sensor and Fusion tests, see the [Activity v2 overview](../README.md).

## Bench validation

On the 8 MB No PSRAM Feather, `Lsa4` and `Lba10` delivered 24.91 USB and 9.96 BLE sensor rows/s in `m4`. Changing USB to `Lsa8` gave 12.45 USB and 9.96 BLE rows/s. Changing BLE to `Lba5` gave 12.45 USB and 19.92 BLE rows/s in both `m4` and `m7`. GNSS held at 1.00 record/s per link. The run recorded three USB sensor drops and zero BLE sensor or GNSS drops.

The BLE bench verified that `Lb` and `x` sent their replies before disconnect. Unsubscribing during help closed the peer, and a fresh subscription received the schema before telemetry resumed. In a temporary bench build with BLE output paused, the watchdog disconnected the subscribed peer after 5.30 seconds. Acquisition and USB output continued, and after reconnect the client received the schema before fresh sensor rows. The normal application was restored after the test.

The OLED power commands were visually confirmed, and the battery gauge continued updating with the OLED off. The D12 hold-and-release test kept the OLED off until the wake press, then returned to the Status page and reported a valid gauge reading. After a full power cycle with the USB monitor closed, the retained startup report showed the saved `m3`/`A1` profile, GNSS power requested on, and telemetry off. The D10 level and GNSS backup voltage during sleep remain open electrical checks. [Activity v2 task list](TaskList.md#harmonize-with-firmware-specifications)

The pre-command and current builds each ran eight matched 16-second windows at 100 kHz I²C on the battery-connected No PSRAM Feather. Each active link delivered 24.91 Fusion rows/s with `La4`. With GNSS receiving in `m7`, both links also delivered about one GNSS record per second. Neither build recorded new sensor misses, read errors, or Fusion timing gaps. The baseline counted six USB sensor-row drops across the windows. The current build counted zero.

With USB streaming on the current build, `Lq1` reduced core 1 busy time from 73.0% to 22.3% in `m5` and from 70.0% to 26.1% in `m6`. The measured `m6` peak data-ready-to-read latencies increased. Both modes keep the wait opt-in. Battery current was deferred for this run. [Acquisition timing and wait results](TaskList.md#interrupt-driven-wait-in-active-acquisition)
