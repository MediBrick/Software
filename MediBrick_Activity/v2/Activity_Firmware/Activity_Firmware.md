# MediBrick Activity v2 Firmware

The firmware uses BMI323 and BMM350 data-ready interrupts to update Fusion on the Adafruit Feather ESP32-S3. It also reads BMP581 pressure and temperature from a separate data-ready interrupt on the same I²C bus. The MAX-M10S uses UART1 and starts powered off. USB and BLE Serial provide status, commands, and timestamped CSV telemetry. D12 controls deep sleep and wake.

## Installation

1. Install or update the Activity libraries using the root [Bash](../../../install_libraries.sh) or [PowerShell](../../../install_libraries.ps1) installer. Activity requires BLESerial 2.0.1 or later in the 2.x series for `LineReader::pollResult()`. The installers can fetch the 2.0.1 tag directly from GitHub. If an older BLESerial is already installed through Arduino Library Manager, update it there or uninstall that copy before running the Git installer to avoid duplicate libraries. The BMI323 library must provide `defaultSampling()` and `setSampling(const Sampling&)`. Update `UUtzinger_Fusion` to a checkout that includes the magnetic alignment API `magCalibration.apply(raw, sensorToBody)`. Calibration sites use XYZgeomag 2.1.0 with WMM2025.
2. Open [Activity_Firmware.ino](Activity_Firmware.ino) in the Arduino IDE. Select **Adafruit Feather ESP32-S3 No PSRAM** for the 8 MB No PSRAM board, or **Adafruit Feather ESP32-S3 2MB PSRAM** if that is the board you have. Under **Tools**, set **USB Mode** to **Hardware CDC and JTAG**, **USB CDC On Boot** to **Enabled**, and **Upload Mode** to **UART0 / Hardware CDC**.
3. Wire BMI323 INT1 to D5, BMM350 INT to D6, and BMP581 data-ready to D9. See the [board pin map](../Specifications.md) for I²C and power. Connect the Feather over USB, select its port, and upload the sketch.

To compile for the No PSRAM board, run this command from the Software repository root.

```sh
arduino-cli compile --fqbn esp32:esp32:adafruit_feather_esp32s3_nopsram:USBMode=hwcdc,CDCOnBoot=cdc,UploadMode=default MediBrick_Activity/v2/Activity_Firmware
```

For the 2 MB PSRAM board, use `adafruit_feather_esp32s3` as the board ID in the FQBN.

## Usage

Open the Arduino Serial Monitor and select **New Line**. The default host serial setting is 500000 baud. Native USB CDC ignores the baud rate. Type a command and press Enter.

USB and BLE accept CR, LF, or CRLF as a command terminator. Commands can contain up to 191 characters of printable ASCII or tabs. The firmware discards an invalid or oversized command through its terminator and reports the error on the link that sent it.

With autostart enabled, the firmware starts the selected I²C sensors without waiting for a terminal. It queues the boot report for USB and keeps a copy available through `i` on USB or BLE. For a bench pause, set `kSerialTriggerSeconds` in the sketch to a positive number. Press Enter to start early, then send commands after the firmware banner.

Keep the brick still during Fusion startup. The default profile uses BMI323 at 100 Hz, BMM350 at 25 Hz, and identity calibration. With magnetic input enabled, Fusion uses the latest magnetic sample at or before each fresh IMU pair, up to 80 ms old at the default rate. Enter measured coefficients with the [Fusion commands](#fusion-and-sensor-calibration).

### Commands

| Command | Function |
|---|---|
| `?` | Show the Stethoscope-style help menu and firmware version. |
| `s` | Show the current engineering settings and nominal USB row rate. The settings lines include commands you can copy. |
| `i` | Show the boot report, heap and CPU diagnostics, and current sensor, Fusion, GNSS, USB, and BLE status. |
| `m` / `m0`–`m7` | Show the current measurement mode or select one from the table below. |
| `>` / `<` / `.` | Start, stop, or toggle measurement in the selected mode. |
| `A` / `A0` / `A1` | Show the measurement status or set boot autostart off or on. Save with `Ps`. |
| `z` | Toggle telemetry on the selected links. Reporting starts off. |
| `zS` / `zs` | Turn USB telemetry on / off. |
| `zB` / `zb` | Turn BLE telemetry on / off. |
| `zA` / `za` | Turn telemetry on / off for both links. |
| `x` | Reboot. |
| `Ps`, `Pl`, `Pd` | Save settings to ESP32 flash, load and apply saved settings, or display the saved settings. |
| `Pc` | Clear the saved settings. The running profile stays active until you change it or reboot. |
| `Pr`, `Pr1` | Apply the board defaults. Send `Ps` if you want to save them. |

### Measurement modes

| Mode | Sources |
|---|---|
| `m0` | Off. Commands and link settings remain accessible. |
| `m1` | AHRS using BMI323, BMM350, and Fusion. |
| `m2` | AHRS and BMP581 pressure. This is the default. |
| `m3` | MAX-M10S GNSS only. |
| `m4` | AHRS, BMP581, and MAX-M10S GNSS. |
| `m5` | Fusion Euler angles and flags, NED residual acceleration, and NED angular rate. |
| `m6` | Fusion output and BMP581 pressure. |
| `m7` | Fusion output, BMP581 pressure, and MAX-M10S GNSS. |

Selecting `m1`–`m7` starts that mode. `<` pauses acquisition and requests GNSS power-off while keeping the selected mode. `>` resumes it, and `.` toggles it. When resuming AHRS after a stop, allow Fusion to converge again. The BMP581 enters standby when disabled. BMI323 and BMM350 stay configured with data-ready output disabled while paused.

Telemetry uses a separate switch. `z` and the link-specific `z` commands control output while acquisition can continue. A measurement stop leaves the output selection intact so streaming can resume with the selected mode. Queued records can finish draining after a stop.

The default is `m2` with `A1`. `A0` and `A1` affect the next boot after `Ps`. At every boot, including wake from deep sleep, GNSS stays off. A saved `m3` stays stopped, and a saved `m4` or `m7` with `A1` starts attitude and pressure acquisition. After boot, selecting or explicitly starting `m3`, `m4`, or `m7` can power the receiver. `G1` and `G0` remain manual overrides, including in modes that omit GNSS.

`Pl` and `Pr` apply the selected profile to the current run state. A stopped session stays stopped, and loading a profile never turns on GNSS. Older saved profiles retain their stored settings and inherit defaults for fields introduced later, including the Fusion settings.

### Diagnostics

The boot report records the profile used at startup, sensor addresses and setup results, and whether Fusion and BLE started. It keeps the failed setup operation if the firmware falls back from a saved sensor profile. The rest of the `i` reply shows live sample ages, requested and observed rates, interrupt and sample counts, read misses, last driver errors, and maximum I²C acquisition service time. The last driver error remains visible after the sensor recovers. GNSS reports the last failed UART probe or receiver setup step.

`i` shows current free internal byte-addressable heap, its low-water mark since boot, and the largest free contiguous block. The largest block indicates how much room is available for a single allocation such as the calibration capture buffer. The allocator's low-water mark can reflect brief allocations between samples.

The main loop samples resources about twice per second. `i` reports the free-heap and largest-block ranges, average loop passes per second with its range, and each core's latest busy percentage with its range. The ranges use sample intervals ending within the last 10 seconds. A blocking operation such as calibration fitting or saving can lengthen a sample interval. CPU busy time is estimated from the change in each core's FreeRTOS idle-task runtime over the sample interval. Loop rate measures how often foreground services run. Battery current needs a separate measurement.

During acquisition, USB warnings identify I²C driver read errors, missed reads, and missing data-ready interrupts. Each sensor repeats an active warning at most every five seconds and reports recovery once after fresh samples resume and the fault has been quiet for one second.

The firmware queues operational logs on USB as `# [INFO]`, `# [WARN]`, or `# [ERROR]` lines. They cover events such as sensor recovery, a BLE restart after a stalled transfer, and a subsystem that failed to start. The BLE library has its own USB diagnostic queue. Both queues preserve room for command replies, and `i` reports their dropped line counts.

The log levels are `l0` (debug), `l1` (info, the default), `l2` (warning), `l3` (error), `l4` (critical), and `l5` (none). Command replies always return on the issuing link. The boot report, help, status, and command errors remain available at `l5`.

### Bluetooth Serial

BLE is off by default. Send `LB` over USB, then connect to **MediBrickActivity** in SerialUI or another Nordic UART Service client and subscribe to notifications. The client can send the same line-based commands as USB. Replies, including `?` and `Lbs`, go to the link that received the command. The BLE connection uses the Stethoscope firmware's unpaired mode.

| Command | Function |
|---|---|
| `LB` / `Lb` | Start advertising / stop BLE. |
| `Ln<name>` | Set the advertised name, up to 24 printable ASCII characters. The next radio start applies it. |
| `Lm0`–`Lm3` | Select Fast, LowPower, LongRange, or Balanced respectively. A running radio restarts. |
| `Lt<dBm>` / `Lta` | Request transmit power from −24 to +9 dBm, or restore the mode default. `Lta` restarts a running radio. |
| `Lbs` | Show BLESerial library statistics. |
| `La<n>` | Send one sensor row per `n` IMU samples on each selected link, from 1 to 255. GNSS keeps its own rate. |
| `Ls<baud>` | Set the host UART rate for the next boot, from 9600 to 2000000 baud. Save with `Ps` and reboot with `x` when using a UART bridge. |
| `Li` / `LI` | Set the shared I²C bus to 100 kHz / 400 kHz. Save with `Ps` to use the selected speed at boot. |
| `Lw0` / `Lw1` / `Lw2` | Use the default 2 ms panel and gauge I²C timeout, or override it with 1 ms or 2 ms for the current session. |
| `l<0–5>` | Set the diagnostic log level from debug through none. |

The defaults are Balanced mode, automatic transmit power, and one sensor row per four IMU samples. Send `Ps` to save the radio state, name, mode, power, log level, decimation, selected telemetry links, host UART rate, and I²C clock. After reboot you can start streaming with `z`. Stopping or restarting BLE disconnects the client. A stalled BLE output stream can restart the radio, so the client may need to reconnect.

`Ls` affects UART bridges. Native USB CDC ignores the setting. The MAX-M10S remains on its separate 9600-baud UART. `Li` and `LI` select the clock for the sensors, battery gauge, and OLED between foreground reads. `i` shows the current selection, and `Pd` shows what is saved in flash.

The default panel and gauge timeout is 2 ms at both 100 kHz and 400 kHz. Use `Lw1` and `Lw2` to compare the timeouts at the same clock. Both overrides reserve the same interval before the next IMU sample. `i` shows the effective timeout and the I²C error counters. The IMU, magnetometer, and barometer use their existing timeout. Reboot or send `Lw0` to restore the default.

### Engineering settings

| Command | Values |
|---|---|
| `I` / `M` | Show the magnitude and body XYZ components of the latest BMI323 acceleration and angular rate, or BMM350 magnetic field. |
| `R<Hz>` | Set the paired BMI323 rate to 25, 50, 100, 200, or 400 Hz. Activity uses hertz. `Ir<Hz>` is an alias. |
| `Ia<g>,<avg>,<mode>,<bw>` | Set accelerometer range to 2, 4, 8, or 16 g and select averaging, power mode, and bandwidth. |
| `Ig<dps>,<avg>,<mode>,<bw>` | Set gyro range to 125, 250, 500, 1000, or 2000 °/s and select averaging, power mode, and bandwidth. |
| `Mr<Hz>,<avg>` | Set BMM350 rate to 1.5625, 3.125, 6.25, 12.5, 25, 50, 100, 200, or 400 Hz and averaging to 1, 2, 4, or 8. |

For BMI323, use modes 3 (low power), 4 (normal), or 7 (high performance). Use bandwidth 2 for ODR/2 or 4 for ODR/4. Averaging choices are 1, 2, 4, 8, 16, 32, and 64. Low-power averaging must satisfy `ODR × averaging < 6400`. BMM350 averaging is limited to 1 at 400 Hz, 2 at 200 Hz, and 4 at 100 Hz.

The board defaults are `R100`, `Ia4,4,3,4`, `Ig500,4,3,4`, `Mr25,4`, and `Li` for 100 kHz I²C. Applying sensor settings briefly pauses acquisition and restarts Fusion. Keep the board still while Fusion reconverges. The firmware tries to restore the previous profile if a write or readback fails. It loads saved settings at boot and falls back to defaults if it cannot apply them. The selectable rates are for engineering tests. Start hardware bring-up at 100 kHz and compare `LI` at the same sample rates if the timing measurements justify trying 400 kHz.

Activity uses Hz for `R` and its alias `Ir`. Stethoscope uses kHz for `R`. Sensor settings entered while AHRS is stopped take effect when AHRS starts.

### Fusion and sensor calibration

Send `F` for the latest Euler angles (roll, pitch, yaw in degrees) and gravity-removed residual acceleration (magnitude and North, East, Down components in m/s²). The `F` snapshot includes acceleration regardless of the `T0`/`T1` streaming setting. Send `Fs` for the Fusion settings or `i` to see whether magnetic feedback is disabled, unavailable, rejected, or in use. These commands work over USB or BLE.

| Command | Function and default |
|---|---|
| `Fm` / `FM` | Disable / enable magnetic input to Fusion. Default `FM`. With `Fm`, yaw is relative and can drift. BMM350 readings remain available through `M` and the full AHRS stream. `Fm0` and `Fm1` are aliases. |
| `Fc` / `FC` | Bypass / apply the entered calibration coefficients. Default `FC`. The coefficients are retained when bypassed. Board axis mapping and Fusion's automatic gyro bias correction still run. `Fc0` and `Fc1` are aliases. |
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

Applying a change while AHRS is running restarts Fusion. Keep the brick still while it settles. Use `Ps` to save both toggles and all calibration values, including `Fmr`. Use `Pl` to reload or `Pd` to view the saved settings. Profiles from before `Fmr` was introduced retain their stored coefficients and get an identity alignment matrix. `Pr` restores the full default profile in RAM.

### Motion

| Command | Function |
|---|---|
| `T` | Show pose (roll, pitch, yaw in degrees), world-frame residual acceleration and angular rate with their magnitudes, velocity, relative position, and the firmware's moving or not-moving state. World-frame vectors use North, East, Down (NED) order. |
| `T0` / `T1` | Disable / enable the NED velocity and relative position columns in the AHRS and Fusion streams. Default `T0`. Use `Ps` to save the choice. |
| `Tz` | Zero velocity and relative position and clear the motion integrator's history and learned motion corrections. The Fusion attitude is retained. |
| `Ts` / `Ts<g>,<deg/s>,<ms>` | Show or set the residual acceleration magnitude in g, gyro magnitude in degrees per second, and quiet time in milliseconds. Defaults are `Ts0.06,3,250`. Use `Ps` to save. |

The `T` angular-rate vector is the latest BMI323 gyro reading rotated from body to world axes using the Fusion pose. Motion estimates are short-term inertial estimates and can drift. The GNSS receiver provides independent position and ground speed.

Either threshold being exceeded marks the brick as moving. The quiet time is measured from the latest sample that exceeded either threshold. These settings take effect immediately, and older saved profiles use the defaults. The detector uses gravity-removed acceleration and the calibrated gyro reading before Fusion's automatic gyro-bias correction. The learned gyro bias starts at zero after reboot. A saved manual gyro offset (`Fgo`) still applies when calibration is enabled.

### Calibration data capture

Start `m1` or another running AHRS or Fusion mode. Hold the brick **TOP up with FRONT pointing away from you**, then send `C1`. Follow the turn and hold prompts for two minutes. The OLED shows the step and countdown when connected. The command link receives the prompts, and `C` repeats the current prompt, remaining time, and pair count over USB or BLE.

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

After capture, the firmware saves `/activity-calibration.csv` to FAT or SPIFFS if available. The previous saved capture is kept as `/activity-calibration.prev`. Only an entirely erased filesystem partition may be initialized automatically. If saving fails, the completed capture stays in RAM until discarded or powered off, and `Ce` can export it directly. The CSV retains all recorded pairs, including turns.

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

The BMP581 samples pressure and die temperature at 25 Hz. Pressure is reported in mbar, numerically equal to hPa. Altitude is standard-atmosphere pressure altitude in metres, using 1013.25 mbar as the default sea-level reference. Local weather affects the estimate.

| Command | Function |
|---|---|
| `Q` | Show the latest pressure, altitude, die temperature, and reference mode. Samples are available in running modes `m2`, `m4`, `m6`, and `m7`. |
| `Qz` | Use the latest fresh pressure as the zero point for both pressure and altitude. Decreasing pressure gives a negative pressure change and positive height change. |
| `Qa` | Return to absolute pressure and pressure altitude above the selected sea-level reference. |
| `Qp<mbar>` | Set the sea-level reference for altitude, for example `Qp1013.25` for standard pressure. |

On reboot the readout returns to absolute mode and the standard sea-level reference.

### MAX-M10S GNSS

The GNSS rail stays off at boot. Attach the antenna before using `G1` or explicitly starting a GNSS mode. The Feather drives active-high `GNSS_EN` on D10, waits 500 ms for the rail, and opens UART1 at 9600 baud with Feather RX on GPIO38 and TX on GPIO39. The default UBX NAV-PVT rate is 1 Hz. The GNSS worker applies receiver settings to RAM and handles retries separately from I²C acquisition.

| Command | Function |
|---|---|
| `G` | Show the `# GNSS_FIELDS` header and most recent fresh `# GNSS` record in the same CSV format as the stream. |
| `Gs` | Show power, receiver and fix state, NAV-PVT data age, requested and configured rates, and observed samples per second. Firmware version appears when available. |
| `Gr<Hz>` | Request a NAV-PVT update rate of 1, 2, or 3 Hz. For example, `Gr2` requests 2 Hz. Applies while running or at the next GNSS start if off. Use `Ps` to save the preference. |
| `G1` | Request GNSS power on for the current session. |
| `G0` | Request power off. The task closes UART1 and releases the signal pins before cutting the rail. |

An unresponsive receiver reports a communication retry. A receiver sending NAV-PVT without a valid position reports that it is acquiring. The firmware treats NAV-PVT as stale after three seconds. `x` requests GNSS shutdown before rebooting. Every reboot starts with the receiver off.

### Display, battery, and sleep

The firmware supports an optional 128×32 SSD1306 OLED at `0x3C` and the Feather's onboard MAX17048 gauge at `0x36`. Connect the OLED to SDA, SCL, 3.3 V, and GND. USB and BLE remain available without a display or battery gauge. [Feather battery monitor](https://learn.adafruit.com/adafruit-esp32-s3-feather/battery-monitor-max17048) · [SSD1306 display interface](https://learn.adafruit.com/adafruit-oled-featherwing/pinouts)

Tap D12 to cycle through these pages in order. The firmware starts on Status.

| Page | Readings |
| --- | --- |
| Status | Measurement mode, sensor and GNSS states, BLE state, and battery level |
| Pressure | BMP581 pressure in mbar, pressure altitude, and sensor temperature. Follows the absolute or zeroed reference selected with `Qa` or `Qz`. |
| Fusion | Roll, pitch, signed yaw, and magnetic heading from 0° to 359.9°. Heading appears after Fusion settles and uses a fresh magnetic sample. |
| GNSS | `LOCKED` with a fresh valid fix, latitude, longitude, mean-sea-level altitude, and satellites used. `UNLOCKED` when a position is unavailable, with receiver status underneath. Use `G1` to power on the receiver. |
| Battery | The Stethoscope battery graphic, charge percentage, voltage, and the gauge's signed percent-per-hour trend. The left bar shows discharge and the right bar shows charge. |
| Accelerometer | Body-frame specific-force magnitude and XYZ components in g. |
| Gyroscope | Body-frame angular-rate magnitude and XYZ components in degrees per second. |
| Magnetometer | Body-frame magnetic-field magnitude and XYZ components in µT. |
| GNSS velocity | 3D speed (`V`), receiver speed accuracy (`sA`), and signed North, East, and Down velocities in m/s with a fresh valid fix. |

The `i` reply includes battery readings, panel I²C errors, and maximum panel service time.

If the OLED fails its startup probe or a transfer fails while running, the firmware retries address `0x3C` about once a second and redraws the screen after it responds. Recovery runs in the foreground I²C service window and pauses during sleep shutdown. Recovery messages are limited to one every 30 seconds. The `i` reply shows failed OLED probes and the last Wire probe status separately from display transfer errors.

The battery is sampled about every five seconds. The OLED checks for changed readings once a second, with immediate redraws on page changes and sleep prompts as the bus schedule allows. It uses cached sensor readings and sends frames in short I²C bursts after acquisition. Display and battery traffic can be deferred when fast IMU sampling leaves too little time before the next data-ready edge.

Connect a momentary button between Feather **D12** and GND. Hold it for at least two seconds and release to enter deep sleep. The optional OLED prompts you to release the button. Press it again to wake on the Status page. The wake-button release leaves that page selected.

Before sleeping, the firmware stops BLE, waits for the GNSS task to close UART1 and switch off the main GNSS rail, then turns off the OLED. The ESP32-S3 holds D10 low through deep sleep. After wake, BLE follows its saved startup setting and the main GNSS rail stays off until an explicit GNSS start.

Activity v2 feeds the GNSS backup rail `V_BACKUP` from the battery through U3 independently of D10. The backup domain and regulator can still draw standby current while the main GNSS rail is off.

### USB and BLE data output

The firmware queues one row per four IMU samples when Fusion updates successfully, about 25 rows per second at the default rates. Each link receives column names when reporting starts or resumes after connecting, when changing modes, and when toggling motion fields. The column header and status replies begin with `#`. The help menu uses plain text with `|` and `=` borders. Select lines that begin with a numeric timestamp to parse sensor CSV.

#### Streamed records by mode

The table lists sensor field groups in wire order. `T0` is the default. `T1` appends the listed groups to the same sensor row. GNSS is a separate record.

| Mode | Sensor row with `T0` | Appended with `T1` | Separate GNSS records by mode |
|---|---|---|---|
| `m0` Off | None | None | Off |
| `m1` AHRS | Time, IMU, magnetic field, Euler and flags, NED acceleration, barometer placeholders | NED velocity and position | Off |
| `m2` AHRS + Barometer | Time, IMU, magnetic field, Euler and flags, NED acceleration, barometer | NED velocity and position | Off |
| `m3` GNSS | None | None | On |
| `m4` AHRS + Barometer + GNSS | Time, IMU, magnetic field, Euler and flags, NED acceleration, barometer | NED velocity and position | On |
| `m5` Fusion | Time, Euler and flags, NED acceleration, NED angular rate | NED velocity and position | Off |
| `m6` Fusion + Barometer | Time, Euler and flags, NED acceleration, NED angular rate, barometer | NED velocity and position | Off |
| `m7` Fusion + Barometer + GNSS | Time, Euler and flags, NED acceleration, NED angular rate, barometer | NED velocity and position | On |

The GNSS column shows which modes request receiver power when started. Boot keeps GNSS off. `G1` and `G0` can override the mode. In `m1`, the barometer columns stay in the AHRS row with `baro_present=0`.

#### Sensor CSV fields

| Field group | CSV fields in order | Values |
|---|---|---|
| Time | `time_us` | BMI323 data-ready timestamp in microseconds since boot. The 32-bit counter wraps about every 71.6 minutes. |
| IMU | `a_mag_g,ax_g,ay_g,az_g,g_mag_dps,gx_dps,gy_dps,gz_dps` | Specific-force magnitude and components in g, then angular-rate magnitude and components in degrees per second. The body axes point forward, right, and down. Calibration is applied when enabled. |
| Magnetic field | `mag_time_us,m_mag_ut,mx_ut,my_ut,mz_ut,mag_present` | BMM350 timestamp, field magnitude, and body-frame components in µT. The same sample can appear in multiple rows. Timestamp, magnitude, and field are zero when `mag_present` is 0. |
| Euler and flags | `roll_deg,pitch_deg,yaw_deg,moving,startup,mag_used` | Euler angles in degrees, motion and Fusion startup flags, and whether Fusion used magnetic feedback. |
| NED acceleration | `a_ned_mag_mps2,an_mps2,ae_mps2,ad_mps2` | Gravity-removed residual acceleration magnitude and North, East, Down components in m/s². |
| NED angular rate | `g_ned_mag_dps,gn_dps,ge_dps,gd_dps` | Angular-rate magnitude and North, East, Down components in degrees per second. The Fusion pose rotates the BMI323 gyro vector into NED. |
| Barometer | `baro_time_us,baro_present,pressure_abs_mbar,pressure_mbar,altitude_m,baro_temp_c,baro_zeroed` | BMP581 timestamp, sample-present flag, absolute and selected pressure, pressure altitude, temperature, and zero-reference flag. Without a fresh sample, `baro_present`, the timestamp, and measurements are zero. |
| NED velocity and position | `vn_mps,ve_mps,vd_mps,pn_m,pe_m,pd_m` | Inertial velocity in m/s and relative position in m, each in North, East, Down order. |

Each magnitude is the Euclidean norm of the three reported components before rounding. For calibration checks, use the body-frame readings from `I` and `M` or their OLED pages. The body acceleration includes gravity and can be compared to the local gravity target. The residual NED acceleration should be near zero at rest.

USB and BLE have independent output queues. When one fills, the firmware drops whole new rows for that link. The `i` command reports the two links' drop counts separately from sensor misses and read errors.

#### GNSS CSV fields

While telemetry is enabled and the receiver is running, the selected links receive independent `# GNSS` records at the configured NAV-PVT rate, including while acquiring. The streaming and `G` records follow the `# GNSS_FIELDS` header in this order.

| CSV fields in order | Values |
|---|---|
| `rx_us` | Feather timestamp in microseconds when it received NAV-PVT. |
| `fix_valid,fix_type,satellites` | Valid-fix flag, receiver fix type, and satellites used. |
| `utc` | UTC time if the receiver validates both date and time. |
| `lat_deg,lon_deg,msl_m` | Latitude, longitude, and mean-sea-level altitude. |
| `speed_mps` | Receiver's horizontal ground speed in m/s. |
| `vel_mag_mps,vel_n_mps,vel_e_mps,vel_d_mps` | 3D speed computed as `sqrt(velN² + velE² + velD²)`, then the signed North, East, and Down velocities. All four are in m/s. |
| `hacc_m,vacc_m,sacc_mps` | Receiver estimates for horizontal and vertical position accuracy in m and speed accuracy in m/s. |

Position, speed, velocity, and accuracy fields are empty until a valid fix is available. The `i` command reports dropped GNSS records separately from IMU rows.

For separate sensor and Fusion tests, see the [Activity v2 overview](../README.md).
