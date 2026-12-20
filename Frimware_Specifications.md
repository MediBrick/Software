# MediBrick Firmware Specifications

Use this specification for new MediBrick firmware and when harmonizing existing sketches. It defines the shared operator interface, startup and sleep behavior, diagnostics, and transport behavior. Each brick documents its own wiring, supported modes, acquisition timing, defaults, and telemetry fields.

## Dependencies

MediBrick Firmware implementations use
- UUtiznger_BLESerial for Bluetooth communication
- Linereader from BLESerial library to read user commands from UBS and BLESerial
- Preferences for nonvolatile storage
- UUtiznger_RingBuffer to buffer data (e.g. output streams)
- UUtzinger_logger to display warnings, errors, command replies and data where appropriate
- ESP sleep functions
- Device drivers as individually specified for each MediBrick project

as external dependencies

## Commands and help

Use LineReader from BLESerial library to handle input commands.

Put **General Commands** and **Data and Start/Stop** at the top of the `?` help menu. Group persistence, measurement modes, link and reporting settings, and engineering commands for each sensor or subsystem below them. Show case-sensitive forms, units, valid ranges, and any setting that takes effect only after reboot. Include the firmware version in the help.

Validate an entire numeric argument before conversion to the stored type or application to the driver. Reject fractional values for integer settings and preserve the current configuration if validation fails.

| Command | Shared behavior |
|---|---|
| `?` | Show help and the firmware version. |
| `i` | Show the retained boot report and current system, sensor, and link status. |
| `s` | Show current settings. Use copyable command syntax for settings the operator may want to reapply. |
| `m` / `m<n>` | Show or select the measurement mode. `m0` stops measurement. Document the sensors and outputs of each other mode. |
| `>` / `<` / `.` | Start, stop, or toggle measurement in the selected mode. |
| `A` / `A0` / `A1` | Show, disable, or enable acquisition autostart. Telemetry starts off independently. Save with `Ps`. |
| `z` | Toggle telemetry on the selected links. |
| `zS` / `zs` | Enable or disable USB telemetry. |
| `zB` / `zb` | Enable or disable BLE telemetry. |
| `zA` / `za` | Enable or disable telemetry on both links. |
| `Ps` / `Pl` / `Pd` | Save, load and apply, or display the saved profile. |
| `Pc` / `Pr` | Clear the saved profile or apply factory defaults in RAM. |
| `x` | Reboot after the applicable peripheral and transport shutdown steps. |

Use an uppercase sensor or subsystem letter for a one-shot reading and the same letter followed by lowercase `s` for settings or status when the prefix is free. For example, Activity uses `I` for IMU readings, `M` for magnetic field, `Q` for pressure, `F` for fused attitude, `Fs` for Fusion settings, and `G` / `Gs` for a GNSS record and receiver status. Give settings commands explicit units and document brick-specific exceptions and aliases.

Use `L` for links, with `Li` for I²C, `Ls` for USB or the host UART, and `Lb` for Bluetooth. For USB and BLE, the third letter identifies the operation.

| Suffix | USB command | BLE command | Shared behavior where supported |
|---|---|---|---|
| `a` | `Lsa` / `Lsa<n>` | `Lba` / `Lba<n>` | Show or set decimation from 1 to 255 for that link. Emit one row or record per `n` eligible samples after acquisition and processing. A change leaves the acquisition rate, averaging, display updates, and the other link's factor unchanged. Save with `Ps`. |
| `s` | `Lss` | `Lbs` | Show transport status on the issuing link. Include queue depth and drops where available. |
| `u` | `Lsu` / `Lsu<bytes/s>` | `Lbu` / `Lbu<bytes/s>` | Show or set the usable payload throughput estimate in bytes/s. Document the supported range for the build. |
| `r` | `Lsr` | `Lbr` | Show the nominal telemetry row or record rate after decimation. Identify the affected stream if the link carries more than one. |

| Link or engineering command | Shared behavior where supported |
|---|---|
| `Li` / `LI` | Select 100 kHz or 400 kHz on a shared I²C bus that supports both. Validate the faster setting on the assembled brick. |
| `Lir` | Restart the I²C controller where recovery is supported. |
| `Ls<baud>` | Set the host UART baud rate. Document when it takes effect. For native USB CDC, explain that the UART baud setting has no effect on USB. |
| `l` / `l<0–5>` | Show or set the logger level. |
| `LB` / `Lb` | Start BLE advertising or stop BLE. Document the brick's default and save the boot preference with `Ps`. |
| `Lbm<0–3>` | Select 0 Fast, 1 LowPower, 2 LongRange, or 3 Balanced. Document which modes the build supports and when changing mode restarts the radio. |
| `Lbn<name>` | Set the advertised BLE name. Use 1–21 printable ASCII characters. Shorten longer names to the first 21 characters and report a warning that shows the resulting name. Apply the name on the next radio start and save it with `Ps`. |
| `Lbp<dBm>` / `Lbpd` | Set BLE transmit power in dBm or restore the mode's default power. Document the build's supported power values and when changes take effect. |
| `Lq` / `Lq0` / `Lq1` / `Lqd` | Where supported, show the acquisition wait policy, select polling or bounded waiting, or restore the documented default for the mode or board. Document whether the override is live-only or saved. Show when a timing guard keeps the loop polling. |
| `O` / `o` | Turn the OLED on or off where supported and where these spellings are available. Document any existing brick-specific conflict. |
| `Oc` / `Oc<0–255>` | Show or set OLED contrast where supported. Save the selected value with `Ps`. |

When migrating a firmware, show the canonical spellings in help. Document any compatibility aliases required by existing clients and give a command mapping for spellings being retired. Activity's legacy `Lr` restarts I²C and maps to `Lir`, while Temperature's legacy `Lr<bytes/s>` sets the BLE estimate and maps to `Lbu<bytes/s>`. Where their behavior matches, map `Lu` to `Lsu`, `Ln` to `Lbn`, `Lm` to `Lbm`, `Lt` / `Lta` to `Lbp` / `Lbpd`, and `Lc` to `Oc`. If a compatibility alias for `La<n>` is kept, set both link factors and have `La` show both values. When loading an older saved profile with a shared factor, initialize both link factors from it.

Use separate line-reader state for USB and BLE. Accept CR, LF, and CRLF, enforce a bounded command length, and discard an invalid or oversized command through its terminator. When a BLE peer disconnects or unsubscribes, discard its partial commands and queued replies and telemetry, including pending bytes in the BLE library, before servicing a new subscription. Give command reads a per-pass budget so heavy input leaves time for acquisition.

When the BLE controller has accepted notifications from an ended subscription and they cannot be canceled, close the peer connection so its controller queue cannot carry into a fresh subscription. Keep the BLE host running through unsubscribe and stall recovery when the stack supports peer-only disconnect. Wait until that connection closes before allowing fresh BLE output. Verify that acquisition and the other transport continue during recovery.

Use the same 21-character cap for factory BLE names and names loaded from older saved profiles so every name passed to the advertiser fits the limit.

### BLE radio lifecycle

- If BLE is already active, re-selecting the active mode leaves the connection in place. When a command or live profile change requires a radio restart, give the command reply a bounded time to drain before closing the peer. Apply the same reply-drain rule before an explicit radio stop, reboot, or sleep.
- Run full stack shutdown from the foreground or a task that owns the BLE lifecycle. Have BLE callbacks signal that task to do the work. Stop accepting new BLE output during the transition, and finish host-task shutdown before freeing controller resources or starting the stack again. Report the resulting live radio state and any failed transition in `i` or `Lbs`.
- Give the peer a bounded grace period to disconnect. If the platform has a verified stack shutdown path that can terminate a lingering peer, an explicit radio stop or restart can use that path after the grace period. Otherwise report the timeout and keep the radio state observable. Document how an incomplete shutdown affects sleep, reboot, and profile application.
- Verify the shutdown sequence with the board core and BLE library versions used in the build. Temperature Firmware on ESP32-C5 hit a FreeRTOS abort when the NimBLE host task returned during teardown. Its tested Arduino ESP32 4.0.0 and NimBLE-Arduino 2.6.0 build uses a C5-specific patch that lets the shutdown caller delete the host task after the host services the stop event. [Temperature Firmware bench results](MediBrick_Temperature/TaskList.md#replies-ble-sessions-and-telemetry) · [C5 build instructions](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md#building)

### Help Screen Layout

Use the following examples as a layout template. Include only commands and modes supported by the current build. Replace placeholders with real command syntax and show brick-specific defaults, ranges, and effects such as a BLE reconnect where they apply. Put detailed diagnostics and observed rates in status replies. When validating help, check that the longest supported menu fits the reply reserve, including `[#] ` prefixes and line endings, and is complete on the issuing link at `l5`.

General and persistence sections

```text
===================================================================================
| MediBrick <brick> Firmware <version>                                            |
===================================================================================
| GENERAL COMMANDS                       | DATA AND START/STOP                    |
|----------------------------------------|----------------------------------------|
| ?: show this help                      | z: toggle reporting on selected links  |
| s: show current settings               | zS / zs: USB telemetry on / off        |
| i: show boot report, status, limits    | zB / zb: BLE telemetry on / off        |
| x: reboot                              | zA / za: both links on / off           |
| Button: tap to change display page     | .: toggle measurement                  |
| Hold 2 s to request sleep              | >: start measurement                   |
| Press again to wake                    | <: stop measurement                    |
| l / l<0-5>: show / set logger level    | A / A0 / A1: show / disable / enable   |
|  0 debug, 1 info, 2 warning, 3 error   | acquisition autostart at boot          |
|  4 critical, 5 none                    |                                        |
|========================================|========================================|
| PERSISTENCE                            | MEASUREMENT MODES                      |
|----------------------------------------|----------------------------------------|
| Ps: save current settings              | m: show mode and run state             |
| Pl: load and apply saved settings      | m0: stop acquisition, keep mode        |
| Pd: display saved settings             | m1: <brick-specific mode>              |
| Pc: clear the saved profile            | m2: <brick-specific mode>              |
| Pr: apply factory defaults in RAM      |                                        |
```

Engineering sections

Group engineering commands by sensor or actuator. Shared commands and link prefixes take precedence in new command assignments. The following are brick-specific grouping examples and candidates. Check the full command token against the shared commands before adopting a prefix.

- OLED-equipped bricks can use the OLED group shown below. `Ot<0–2>` is an example of a brick-specific panel I²C transaction timeout selector, with 0 for the build default, 1 for 1 ms, and 2 for 2 ms.
- Stethoscope can group filtering under `F`, gain under `G`, subtraction under `N`, sampling rate under `R`, simulation under `T`, and quantization under `B`. Check existing alias and audio I/O tokens against shared `A` and OLED `O` / `o`.
- Activity uses `I` for IMU, `M` for magnetometer, `Q` for pressure, `G` for GNSS, `F` for Fusion, and `C` for calibration.
- Spirometer can use `Q` for pressure and `V` for volume.
- ECG and BioZ can use `E` for ECG, `B` for BioZ, and `C` for calibration. Give BioZ scan and safety separate command tokens wherever both are present.
- Pulse oximetry can group receiver, transmitter, hardware, and acquisition under `R`, `T`, `X`, and `M`. Check existing LED tokens against the shared `L` link namespace.

```text
|========================================|========================================|
| ENGINEERING: OLED                      | ENGINEERING: <SENSOR OR ACTUATOR>      |
|----------------------------------------|----------------------------------------|
| O / o: panel on / off                  | <command>: <action and units>          |
| Oc / Oc<0-255>: OLED contrast          |                                        |
| Ot<0-2>: I2C timeout default/1/2 ms    |                                        |
```
Link sections

```text
|========================================|========================================|
| LINK: I2C                                                                       |
|----------------------------------------|----------------------------------------|
| Lir: restart I2C controller            | Li / LI: I2C 100 / 400 kHz             |
|========================================|========================================|
| LINK: USB                                                                       |
|----------------------------------------|----------------------------------------|
| Ls<baud>: host UART rate at boot       | Native USB CDC ignores UART baud       |
| Lsa / Lsa<n>: decimation 1..255        | Lsu / Lsu<bytes/s>: throughput est.    |
| Lss: transport status                  | Lsr: show nominal row rate             |
|========================================|========================================|
| LINK: BLUETOOTH                                                                 |
|----------------------------------------|----------------------------------------|
| Lb / LB: BLE stop / start              | Lbm<0-3>: BLE link mode                |
| Lbn<name>: name at next radio start    |  0 Fast, 1 LowPower,                   |
| Lbp<dBm>: TX power, -24..+9 dBm        |  2 LongRange, 3 Balanced               |
| Lbpd: restore mode default power       |                                        |
| Lba / Lba<n>: decimation 1..255        | Lbu / Lbu<bytes/s>: throughput est.    |
| Lbs: transport status                  | Lbr: show nominal row rate             |
```

Debugging sections can list brick-specific bench overrides where implemented.

```text
|========================================|========================================|
| DEBUGGING                                                                       |
|----------------------------------------|----------------------------------------|
| Lp0 / Lp1: pause / resume panel I2C    |                                        |
| Lq0 / Lq1: sensor wait off / on        |                                        |
| Lqd: restore mode default sensor wait  |                                        |
```

Closing

```text
===================================================================================
| Save settings with Ps to restore them at boot.                                  |
===================================================================================
```

## Measurement, startup, and sleep

- Keep the measurement mode, live acquisition state, autostart policy, and link telemetry state independent. At reboot or deep-sleep wake, once the power checks pass, `A1` starts the sensors selected by the saved profile and `A0` leaves acquisition stopped until `>`. Telemetry starts off and is enabled separately with the `z` commands.
- Set a board-appropriate factory mode and default autostart policy. Apply saved sensor rates, calibration, and optional peripheral choices before acquisition. A setting such as Activity's `G1` or `G0` controls GNSS immediately and becomes part of the startup profile after `Ps`. The saved choice follows `A0` / `A1`. A temporary stop or sleep preserves the profile.
- Validate a versioned saved profile before applying it. Migrate older settings, supply defaults for newly added fields, and preserve the last usable configuration when a live hardware change fails. Report the failed operation and retain it in `i`. Keep help and diagnostics available with partial hardware failures.
- Start without waiting for a terminal. Retain the boot report for `i` so a late USB connection or a BLE client can see the startup results.
- Initialize serial and the diagnostic sink before constructing drivers that can log or use hardware from their constructors. Verify a real cold boot on each supported target, including startup with the USB monitor closed. [Temperature Firmware startup findings](MediBrick_Temperature/TaskList.md#esp32-c5-implementation-progress)
- On bricks with a wake button, use a debounced short press to cycle display pages and a long press to request deep sleep. Match the entry policy to the board's wake mechanism. For level-triggered wake, wait for the wake input to be inactive before entering sleep. For edge-triggered wake, verify that holding and then releasing the button leaves the MCU asleep until a new press. Consume the release of a button still held at wake before accepting page changes or another sleep request. Document the hold time, wake pin, polarity, and any release requirement. [Temperature Firmware button validation](MediBrick_Temperature/TaskList.md#acquisition-status-display-and-power)
- Before the MCU sleeps, stop streaming and radio work, quiesce acquisition, disable unused interrupt outputs, and put each initialized peripheral into its supported sleep, suspend, or standby mode. Turn off the display. For switched peripherals, close interfaces and release pins as needed before cutting the main rail, and hold the enable at the required level during sleep. Preserve a separate backup supply if the hardware uses one, as Activity does for GNSS.
- Bound shutdown waits. Report a failed peripheral transition, and document when the firmware uses a fallback or cancels sleep. If sleep is rejected after shutdown, restore the peripherals needed by the active session. After wake, bring up the required devices using the saved profile. Verify that the fuel gauge resumes if it was put to sleep.

### Automatic low-battery shutdown

- On bricks powered by a standard single-cell 3.7 V nominal, 4.2 V charge-limit LiPo, use **3.30 V at the battery terminals under load** as the default firmware shutdown threshold and **3.50 V** as the default battery-only restart threshold after a low-battery shutdown. Raise the thresholds if the pack's specified minimum discharge voltage, voltage sag, or the board's operating limits require more margin. Document the values used on each board. [Single-cell discharge under load](https://www.ti.com/document-viewer/lit/html/slvaez1)
- While operating on battery power, automatically enter deep sleep when voltage stays at or below the shutdown threshold for the documented confirmation interval. Use fresh, valid measurements throughout the interval and recheck voltage, power source, and wake input before entering sleep. Publish all fields of a multi-read gauge sample together and invalidate its freshness on a failed read. An estimated charge percentage may drive a warning. Use measured voltage for the shutdown decision.
- Use the normal peripheral shutdown sequence and preserve the saved profile. Bound shutdown waits and document the fallback for a failed peripheral transition so the firmware does not continue its normal workload indefinitely on a depleted battery.
- Check battery voltage at battery-only cold boot and wake before starting acquisition, BLE, or switched peripherals such as GNSS. If the voltage is at or below the shutdown threshold, or a wake from low-battery shutdown still has less than the restart voltage, return to sleep without starting those loads. A missing or stale reading cannot clear a low-battery shutdown. Verify and document how the board resumes on external power, including any button press or reset required after plugging in USB. Determine external power from a board-supported power indication, independent of whether a USB serial terminal is open. [Feather USB power and charging](https://learn.adafruit.com/adafruit-esp32-s3-feather/power-management)
- Require a protected pack or equivalent hardware over-discharge protection. Account for current that continues in deep sleep, including any battery-fed backup rails. [Single-cell hardware protection](https://www.ti.com/product/BQ2970)

### Optional bench pause with `serialTrigger()`

Activity calls `serialTrigger(kSerialTriggerSeconds)` after opening USB Serial and setting up logging, before bringing up the sensors. The default is **0 seconds**, so production startup and D12 wake proceed immediately.

For bench work, set a positive timeout to give the operator time to open the terminal before sensor initialization. Drain the USB output during the wait so the prompt can reach a terminal that opens late. Continue when input arrives or the timeout expires. Consume the bytes that ended the pause before normal command processing begins. Yield during the wait and let startup finish if no host connects. Treat the retained `i` report as the standard way to inspect startup after the fact. [Activity setup and boot pause](MediBrick_Activity/v2/Activity_Firmware/Activity_Firmware.ino)

## Sketch and source organization

Keep a small sketch in its `.ino` while the boot sequence, main loop, and command dispatch are easy to follow. Split out a subsystem when it owns a distinct hardware lifecycle, bus, task, interrupt state, or substantial algorithm. Use that ownership boundary to decide where to split.

- Keep board selection, `setup()` and `loop()`, operator-facing defaults, mode and power policy, command dispatch and help, and telemetry schema visible from the `.ino`. Put a shared pin map or board profile in a board header when the main sketch and standalone tests use it.
- Co-locate each module's `.h` and `.cpp` beside the sketch. Declare the types and operations its callers need in the header. Keep driver objects, helpers, and implementation state private where practical. Pass the settings or dependencies the module needs through its public interface.
- Use a shared library when multiple bricks or standalone sketches can use the same tested interface. Keep brick-specific behavior local during a port until the common behavior is clear.

Activity keeps I²C sensor acquisition and interrupt handling in `SensorAcquisition.cpp` / `.h`, OLED and gauge transactions in `ActivityPanel.cpp` / `.h`, and UART, receiver configuration, and GNSS rail sequencing in `GnssReceiver.cpp` / `.h`. The sketch decides when to start each subsystem and what to report. [Activity source organization](Firmware_Comparison.md#source-layout-decision)

## Acquisition, scheduling, and power

- Give sampling and timestamp capture priority over formatting, transport, and display updates. Keep ISR work bounded to operations such as recording a timestamp, incrementing a count, and signaling the acquisition task. Preserve event counts when wake signals coalesce. Use acquisition timestamps for processing and reports.
- For foreground FIFO or DMA acquisition, drain pending data before applying commands that change its interpretation or servicing optional peripherals. Process a buffered batch with the configuration that produced it. Validate channel order, calibration, and sample or frame limits on each target using the selected driver. Give shutdown and failed initialization a defined cleanup path so acquisition can be retried.
- Give a shared bus a clear owner or arbitration policy. Budget sensor reads, bus timeouts, retries, and optional panel traffic against the shortest sample deadline. Keep display and gauge transfers short enough to fit between sensor reads. Use separate workers where an interface can block for longer than the acquisition deadline, such as Activity's GNSS UART.
- Let the foreground task block when idle. Activity uses a one-tick FreeRTOS delay in idle and GNSS-only modes when no link work is pending. Where active sampling supports it, wait on a data-ready event with a bounded timeout for button, command, and panel service. Choose the timeout from the actual RTOS tick period and the brick's timing budget. Bypass the wait for pending reads, retries, connected-link traffic, export, or shutdown as appropriate.
- Qualify wait behavior for the actual mode, sample rates, bus speed, and connected links before making it the default. Retain the acquisition strategy the hardware needs, including FIFO, DMA, or block processing. Keep decimation downstream so changing the stream rate preserves acquisition and processing rates.
- Verify what a driver's readiness API reports. A configured read size or buffer capacity provides no data-ready signal. Where no event is exposed, qualify a short wait after a read produces no complete samples. Bound it using the effective tick period and acquisition buffer headroom. Skip the wait when the guard fails or command, reply, transport, or panel work is due. Report the effective wait policy and a wait counter when practical. Compare accepted samples, drain gaps, and reply latency with and without the wait. The Temperature C5 bench measured lower CPU busy time at the same bin rate. Battery-life claims require a current comparison under matched workloads. [Temperature Firmware active wait results](MediBrick_Temperature/TaskList.md#acquisition-status-display-and-power)
- Check task affinity against the board's available cores. For BLESerial versions whose task pump pins workers to core 1, use polling on single-core ESP32 targets such as the C5. Service `ble.update()` regularly during acquisition and while idle. [Temperature Firmware startup findings](MediBrick_Temperature/TaskList.md#esp32-c5-implementation-progress)
- Compare the original and candidate firmware on the same board, using the same sensor settings, display, radio state, and workload. Record battery current and voltage as well as timing, misses, drops, and command response. Measure sleep current with USB unplugged when evaluating battery runtime. Use CPU load to explain the result and battery current to measure it. [Activity hardware validation and bench results](MediBrick_Activity/v2/TaskList.md)

## Replies and diagnostics

Use `UUtzinger_logger` for severity labels and log-level filtering. Set the background logger destination at setup. Send unsolicited driver, firmware, and BLE diagnostics to a buffered USB sink by default. Configure or disable independent driver logging when it would bypass the firmware's routing or write limits. Keep BLE transport diagnostics on a sink independent of the BLE writer. Use the logger's explicit-output formatter, `logVPrintLevellnTo()`, `logVPrintLevelTo()`, for command diagnostics directed to the issuing link's reply buffer.

| Output | Format and routing |
|---|---|
| Explicit query or help | Human-readable lines start with `[#] ` and go to the issuing link at every log level. This includes a query's indication that data is stale or unavailable. |
| Successful setting or action | `[INFO]` on the issuing link. The same threshold applies to any automatic readback attached to the change. |
| Recoverable fault or degraded operation | `[WARN]` with the affected device or operation. |
| Rejected command or failed operation | `[ERROR]` with the operation and driver status when available. Send synchronous command errors to the issuing link. |
| Telemetry and exports | Documented records and framing. Use the transport queue rather than the diagnostic formatter for continuous data. |

Use the logger's level mapping `l0` debug, `l1` info, `l2` warning, `l3` error, `l4` critical, and `l5` none. At `l2`, successful settings changes are silent. At `l3`, a rejected setting still reports an error. At `l5`, explicit readings, help, and status remain available. Keep instructions and metadata required to complete a requested workflow available, such as calibration prompts and export framing.

The `i` report should include the following where the platform supports them.

- Firmware and board identity, uptime, wake reason, saved or default profile, and boot setup results.
- Current measurement mode, autostart, output links, bus clock, and sensor power and run states.
- Requested and observed sensor rates, sample age, interrupt and accepted-sample counts, missed samples, read errors, and the last failed operation. For buffered reads, identify the rate observation window and distinguish acquisition timestamps from foreground read-completion times. Report accepted samples or bins before link decimation. Show unavailable for a source loss counter, such as DMA overflow, when the driver does not expose it.
- Where available, report each driver's live state, failure count with its reset scope, failed operation, and underlying status code or short transfer count. Preserve the last error after recovery. Count failures even when warning output is suppressed. Rate-limit repeated reports across rapid fault and recovery cycles, and report recovery once for a reported outage after a valid sample or successful device operation. [Temperature Firmware driver status](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md#driver-status)
- Latest per-core CPU busy percentages and main-loop passes per second. Use the RTOS idle runtime where available and identify the observation window. Loop frequency and sensor sample frequency are separate quantities.
- Current free heap, minimum free heap since boot, and largest contiguous free block. Identify the heap region or capabilities being measured. Activity samples resource usage about twice a second and reports the range over the last ten seconds.
- Maximum acquisition and panel service times, interrupt-to-read latency where measured, and queue depth, dropped records, and stall recoveries for each transport.

## Telemetry and backpressure

- Publish a field table for each mode and record type. Specify names, units, order, timestamps, valid-data flags, and how missing or stale values appear. Include vector magnitudes alongside components where they help calibration or bench checks. Identify coordinate frames explicitly, such as body XYZ and world North, East, Down on Activity.
- Format each telemetry record once and enqueue whole records independently per transport. Preserve record boundaries on short writes by retiring only accepted bytes. Keep the unsent suffix queued. Bound the bytes written per pass and use nonblocking transport methods where available.
- Bound driver wait time as well as bytes per pass. For ESP32 builds using native USB CDC on boot, call `Serial.setTxTimeoutMs(0)` after `Serial.begin()` when the board core exposes it. Treat `availableForWrite()` as a snapshot. On a zero or short write, retain the unsent bytes and retry on a later pass so acquisition and the BLE pump can run. Apply this to telemetry, replies, and background diagnostics. If a transport has no nonblocking write and can exceed the foreground timing budget, service it from a separate worker with a bounded queue.
- Reserve room for complete command replies. When a queue fills, drop whole new telemetry records for that link and count the drops. Track reply, diagnostic, and formatter losses separately. A slow or disconnected link must leave acquisition and other links running. Measure reply latency under overload because a reserve protects queue space while replies may still wait behind queued telemetry.
- For high-rate BLE text telemetry, consider batching queued records with both a payload limit and a maximum hold time. Send when either limit is reached. When a reply is queued, stop waiting for the batch to fill and drain up to that reply in FIFO order. Preserve record framing and retry only the unsent suffix on short writes. Select the limits using measured notification spacing, queue pressure, and command response time at the brick's full telemetry rate. [Temperature Firmware batching results](MediBrick_Temperature/TaskList.md#validation-and-documentation)
- Label transport counters by the stage they observe, such as bytes accepted into a firmware or library queue, notification submissions, or records received by the host. Assess delivery from a host capture. For a stall watchdog, require sustained queued work with no progress for a bounded interval. Record the affected session and verify that peer recovery leaves acquisition and the healthy link running.
- Queue each schema header on the same link and ahead of the first data row it describes. Repeat it when reporting starts, after a detectable reconnect, and whenever a mode or feature changes the fields. If queue space is unavailable, retry the header before adding rows in the new format. Preserve existing record tags and numeric field order where practical. Keep headers, `[#]` replies, and severity messages visible in the terminal and filter them out before parsing plot data. Test mixed input on USB and BLE for extra samples or channels. [Temperature Firmware telemetry format](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md#output)

## OLED Display

- Keep a predictable page order with a status page on wake. Use it to show the wake source and relevant live acquisition, link, or battery state. Use fixed-width numeric fields so signs, decimal points, units, and vector components stay aligned. Choose precision and field widths for the physical display and expected range. Show missing, stale, stopped, or out-of-range values explicitly.
- Use consistent alignment and readable text sizes across status, measurement, battery, and clock pages. For example, Activity's 128 × 32 GNSS clock uses the upper half for UTC time and the lower half for date. It shows `GNSS NO LOCK` when the fix is unavailable.
- Refresh from cached samples. Limit redraw frequency and skip unchanged display regions. Split startup, recovery, and frame transfers into bounded bus steps. Apply a bus timeout to each attempt and back off repeated failures on missing optional devices. Make button feedback and sleep notices prompt within the timing budget. Expose device state and the time spent in display and gauge operations, including failed transactions, in `i`.

## Validation for a new brick or firmware port

1. Compile each supported board configuration. Document the board options, library versions, pin assignments, and engineering defaults. Verify that the expected USB console answers a command after flashing and again after reboot. USB enumeration alone does not establish that the build routes commands to that interface. [Temperature Firmware USB build settings](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md#building)
2. Check factory startup, saved profiles, migration, `A0` and `A1`, and mode transitions. Confirm that sensor acquisition and telemetry can be controlled independently. Verify a legacy profile and its calibration in real nonvolatile storage when migrating. Exercise failed driver startup, retry, and live profile rollback with controlled test fixtures where practical. Keep fault injection disabled in production builds.
3. Test explicit queries at `l5`, successful setter silence at `l2` and `l3`, and command failures on the issuing link. Exercise fragmented commands, reconnects, short writes, and a stalled link while the other link streams.
   - On native USB CDC builds with BLE, keep the USB port open and stop reading it. Confirm backpressure from queue growth or drop deltas. If telemetry alone does not build a sustained backlog, queue a long USB reply such as `?` without resuming reads. Compare accepted sample counts, BLE row delivery, short and long reply latency, and notification gaps against the same workload while USB is draining. Check USB queue recovery after reads resume. Repeat with the USB monitor closed, and with USB disconnected if the board can run on separate power. The Temperature Firmware test preserved ADC bins and complete BLE replies with a USB backlog, while BLE replies sometimes took about two seconds. [Temperature Firmware overload results](MediBrick_Temperature/TaskList.md#replies-ble-sessions-and-telemetry)
   - Test the reverse direction with BLE still subscribed. Use a controlled client or a bench fault fixture to establish a sustained BLE TX stall. Check acquisition counts, USB continuity, the stall watchdog's action, and a clean BLE reconnect afterward. Record actual link tests and injected-fault results separately.
   - Interrupt a multi-packet reply by unsubscribing while keeping the physical link up initially. Verify peer recovery, a fresh schema before samples, absence of old reply bytes on the new connection, and a complete short query reply. Capture initial connection and post-unsubscribe reconnect separately. Use an HCI or ATT trace to distinguish link establishment, service discovery, notification enable, host write request and acknowledgment, and arrival of the firmware reply. Compare the timing with and without telemetry and against the brick's documented response budget. [Temperature Firmware hardware tests](MediBrick_Temperature/TaskList.md#hardware-test-procedures)
   - On each BLE target, verify that selecting the active mode preserves a subscribed connection. Repeat a real mode change and `Lb`/`LB` with a subscribed peer and with no peer. Check reply drain, advertising stop and restart, clean resubscription, and a short command reply after reconnecting. Confirm that uptime continues through radio-only transitions. Where supported, verify the timeout fallback, a power setting or profile change that restarts the radio, and intentional reboot and sleep/wake. Record the board, core and BLE library versions with the results.
4. On hardware, verify acquisition timing with expected rates, the optional display active, and USB and BLE under load. At fixed acquisition settings, vary one link's decimation at a time. Compare pre-decimation sample or bin counts, each link's delivered record rate, and drop deltas. Where practical, repeat with a missing or failing optional panel device and record maximum acquisition service gaps through recovery. Compare CPU usage and battery current at matched workloads to quantify the effect of an active wait.
5. Exercise sleep from active and idle modes. Check that sleep persists through the button hold or release sequence documented for the board and ends on the intended wake event. Verify restored settings, sensor data, and the first OLED page where fitted. Measure active and deep-sleep current with USB disconnected and record regulator enables, jumper settings, and peripheral rail states. Record hardware results separately from builds and host simulations.
   - For battery-powered boards with automatic shutdown, use a battery simulator or programmable supply to verify brief voltage dips, sustained low voltage, stale gauge readings, low-voltage cold boot, and repeated wake attempts below the restart threshold. Verify recovery on battery above the restart threshold and on external power with the USB monitor closed. Measure the remaining battery-side current in shutdown.
