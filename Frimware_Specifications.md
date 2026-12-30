# MediBrick Firmware Specifications

Use this specification for new MediBrick firmware and when harmonizing existing sketches. It defines the shared operator interface, startup and sleep behavior, diagnostics, and transport behavior. Apply the shared requirements to every MediBrick firmware where the hardware supports the feature. Each firmware guide documents supported boards, wiring, modes, timing, defaults, telemetry fields, and hardware constraints. Each firmware’s `TaskList.md` tracks implementation and validation against this specification.

## Dependencies

MediBrick firmware uses these shared dependencies where applicable. Record the supported board core, library versions, and any required patches in the firmware guide. Record the exact versions used for each bench run in its task list.

- `UUtzinger_BLESerial` for BLE communication and its `LineReader` for USB and BLE command input.
- `Preferences` for nonvolatile settings.
- `UUtzinger_RingBuffer` for bounded output queues.
- `UUtzinger_logger` for severity-tagged messages and command replies.
- ESP sleep functions and the device drivers documented for each brick.

## Commands and help

Put **General Commands** and **Data and Start/Stop** at the top of the `?` help menu. Group persistence, measurement modes, link and reporting settings, and engineering commands for each sensor or subsystem below them. Show case-sensitive forms, units, valid ranges, and any setting that takes effect only after reboot. Include the firmware version in the help.

Validate an entire numeric argument before conversion to the stored type or application to the driver. Reject fractional values for integer settings and preserve the current configuration if validation fails.

| Command | Shared behavior |
|---|---|
| `?` | Show help and the firmware version. |
| `H` | Show the telemetry field headers for the current configuration on the issuing link. Available while streaming or stopped. |
| `i` | Show the retained boot report and current system, sensor, and link status. |
| `s` | Show current settings. Use copyable command syntax for settings the operator may want to reapply. |
| `m` / `m<n>` | Show or select the measurement mode. `m0` selects Off. It stops measurement acquisition and can be saved with `Ps`. Document the sensors and outputs of each other mode. |
| `>` / `<` / `.` | Start, stop, or toggle measurement in the selected mode. A start or toggle from Off requires selecting a measurement mode first. |
| `A` / `A0` / `A1` | Show, disable, or enable acquisition autostart. Telemetry starts off independently. Save with `Ps`. |
| `z` | Toggle telemetry on the selected links. |
| `zS` / `zs` | Enable or disable USB telemetry. |
| `zB` / `zb` | Enable or disable BLE telemetry. |
| `zA` / `za` | Enable or disable telemetry on both links. |
| `Ps` / `Pl` / `Pd` | Save the current profile, load and apply the saved profile including its radio settings, or display the saved profile. |
| `Pc` / `Pr` | Clear the saved profile or apply factory defaults in RAM. |
| `x` | Reboot after the applicable peripheral and transport shutdown steps. |

Use an uppercase sensor or subsystem letter for a one-shot reading and the same letter followed by lowercase `s` for settings or status when the prefix is free. For example, Activity uses `I` for IMU readings, `M` for magnetic field, `Q` for pressure, `F` for fused attitude, `Fs` for Fusion settings, and `G` / `Gs` for a GNSS record and receiver status. Give settings commands explicit units and document brick-specific exceptions.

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
| `Lir` | Restart the I²C controller at its current clock where recovery is supported. See [shared I²C recovery](#shared-i2c-recovery). |
| `Ls<baud>` | Set the host UART baud rate. Document when it takes effect. For native USB CDC, explain that the UART baud setting has no effect on USB. |
| `l` / `l<0–5>` | Show or set the logger level. |
| `LB` / `Lb` | Start BLE advertising or stop BLE. Document the brick's default and save the boot preference with `Ps`. |
| `Lbm<0–3>` | Select 0 Fast, 1 LowPower, 2 LongRange, or 3 Balanced. Document which modes the build supports and when changing mode restarts the radio. |
| `Lbn<name>` | Set the advertised BLE name. Use 1–21 printable ASCII characters. Shorten longer names to the first 21 characters and report a warning that shows the resulting name. Apply the name on the next radio start and save it with `Ps`. |
| `Lbp<dBm>` / `Lbpd` | Set BLE transmit power in dBm or restore the mode's default power. Document the build's supported power values and when changes take effect. |
| `Lq` / `Lq0` / `Lq1` / `Lqd` | Where supported, show the acquisition wait policy, select polling or bounded waiting, or restore the documented default for the mode or board. Document whether the override is live-only or saved. Show when a timing guard keeps the loop polling. |
| `O` / `o` | Turn the OLED on or off for the current session where supported and where these spellings are available. Keep the shared I²C bus available to other devices. Document any existing brick-specific conflict. |
| `Oc` / `Oc<0–255>` | Show or set OLED contrast where supported. Save the selected value with `Ps`. |

Use separate line-reader state for USB and BLE. Accept CR, LF, and CRLF, enforce a bounded command length, and discard an invalid or oversized command through its terminator. Give command reads a per-pass budget so heavy input leaves time for acquisition.

### Reconcile commands across firmwares

- Compare each firmware's actual command dispatcher, `?` help, and firmware guide against the shared command tables. Reconcile commands by what they do, including when a spelling has meant different things on different bricks. For example, Activity's old `Lr` restarted I²C and maps to `Lir`. Temperature's old `Lr<bytes/s>` set the BLE payload estimate and maps to `Lbu<bytes/s>`.
- Use one canonical spelling, capitalization, argument syntax, and operator-visible behavior for each shared operation across all firmwares that implement it. Align units, validation, reply routing, and when the setting takes effect or is saved. Document any limits or defaults imposed by the board. Keep commands for device-specific functions, such as GNSS control, thermistor calibration, or audio playback decimation, and document any genuine conflicts with shared spellings.
- Replace superseded spellings in the dispatcher and remove their aliases. Use the canonical forms in help, guides, preset examples, and project test scripts. Give users an old-to-new mapping for updating their own scripts. Keep saved-profile migration independent of command input. For a saved shared telemetry factor, initialize both link factors from it even after retiring `La` and `La<n>`.
- Verify that canonical commands work as documented on every supported link, retired spellings are rejected without changing settings, and device-specific commands and older saved profiles still work.

### Pressure reference and tare

- Where pressure zeroing is supported, document the physical reference condition, the channels affected, the status or readback command, and when the reference is cleared or saved. Use valid pressure samples and retain the previous reference if a requested zero cannot be established. Choose sampling and stability checks for the installed sensor and its measurement purpose.
- Preserve the existing pressure command meanings. Spirometer uses `Qz` with equal pressure at both ports, `Qz0` to clear its session tare, and `Qs` to show the result. Stethoscope uses `Qz` with the cuff open to air. Activity uses `QZ` to set a relative barometer reference and `Qz` to restore absolute pressure and pressure altitude. Retain Activity's absolute pressure field and its existing altitude reference behavior. [Spirometer pressure tare](MediBrick_Spirometer/Spirometer_Firmware/Spirometer_Firmware.md#usb-and-ble-commands) · [Stethoscope pressure controls](MediBrick_Stethoscope/Stethoscope_Firmware/Stethoscope_Firmware.md) · [Activity barometer commands](MediBrick_Activity/v2/Activity_Firmware/Activity_Firmware.md#barometer)

### Help Screen Layout

Use the following examples as a layout template. Include only commands and modes supported by the current build. Replace placeholders with real command syntax and show brick-specific defaults, ranges, and effects such as a BLE reconnect where they apply. Put detailed diagnostics and observed rates in status replies. When validating help, check that the longest supported menu fits the reply reserve, including `[#] ` prefixes and line endings, and is complete on the issuing link at `l5`.

Print `?` as one bordered menu with the brick name and firmware version at the top. Use consistent column widths and keep related commands together. When a note continues on the next line, keep it in the same column, indent it one additional space, and start with lowercase text. Preserve the spelling of commands, acronyms, and mode names. Prefix every line, including the title, borders, and blank separators, with `[#] `. Keep the full menu available on request over USB or BLE. Use a short startup message to point to `?`.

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
|  hold 2 s to request sleep             | >: start measurement                   |
|  press again to wake                   | <: stop measurement                    |
| l / l<0-5>: show / set logger level    | H: show data field headers             |
|  0 debug, 1 info, 2 warning, 3 error   | A / A0 / A1: show / disable / enable   |
|  4 critical, 5 none                    |  acquisition autostart at boot         |
|========================================|========================================|
| PERSISTENCE                            | MEASUREMENT MODES                      |
|----------------------------------------|----------------------------------------|
| Ps: save current settings              | m: show mode and run state             |
| Pl: load and apply saved settings      | m0: select Off                         |
| Pd: display saved settings             | m1: <brick-specific mode>              |
| Pc: clear the saved profile            | m2: <brick-specific mode>              |
| Pr: apply factory defaults in RAM      |                                        |
|========================================|========================================|
```

Engineering sections

Group engineering commands by sensor or actuator. Shared commands and link prefixes take precedence in new command assignments. The following are brick-specific grouping examples and candidates. Check the full command token against the shared commands before adopting a prefix.

- OLED-equipped bricks can use the OLED group shown below. Document any brick-specific timing controls in that firmware’s guide. Activity’s `Lw0` / `Lw1` / `Lw2` are live panel and gauge transaction timeout overrides.
- Stethoscope can group filtering under `F`, gain under `G`, subtraction under `N`, sampling rate under `R`, simulation under `T`, and quantization under `B`. Check existing alias and audio I/O tokens against shared `A` and OLED `O` / `o`.
- Activity uses `I` for IMU, `M` for magnetometer, `Q` for pressure, `G` for GNSS, `F` for Fusion, and `C` for calibration.
- Spirometer can use `Q` for pressure and `V` for volume.
- ECG and BioZ can use `E` for ECG, `B` for BioZ, and `C` for calibration. Give BioZ scan and safety separate command tokens wherever both are present.
- Pulse oximetry can group receiver, transmitter, hardware, and acquisition under `R`, `T`, `X`, and `M`. Check existing LED tokens against the shared `L` link namespace.

Link sections

```text
|========================================|========================================|
| ENGINEERING: OLED                      | LINK: I2C                              |
|----------------------------------------|----------------------------------------|
| O / o: OLED on / off (this session)    | Lir: restart I2C controller            |
| Oc / Oc<0-255>: OLED contrast          | Li / LI: I2C 100 / 400 kHz             |
|========================================|========================================|
| LINK: USB                              | Lsa / Lsa<n>: decimation 1..255        |
|----------------------------------------| Lsu / Lsu<bytes/s>: throughput est.    |
| Ls<baud>: 9600..2000000, at boot       |  500..4000000 bytes/s                  |
|  ignored by native USB CDC             | Lsr: show nominal row rates            |
| Lss: transport status                  |                                        |
|========================================|========================================|
| LINK: BLUETOOTH                        | Lbm<0-3>: BLE link mode, restarts rad  |
|----------------------------------------|  0 Fast, 1 LowPower,                   |
| Lb / LB: BLE stop / start (default off)|  2 LongRange, 3 Balanced (default)     |
| Lbn<name>: 1-21 ASCII, next radio start| Lba / Lba<n>: decimation 1..255        |
| Lbp<dBm>: TX power, -24..+9 dBm        | Lbu / Lbu<bytes/s>: throughput est.    |
| Lbpd: restore mode power, restarts rad |  500..4000000 bytes/s                  |
| Lbs: transport status                  | Lbr: show nominal row rates            |
|========================================|========================================|
```

Debugging sections can list brick-specific bench overrides where implemented.

```text
|========================================|========================================|
| DEBUGGING                              | Lq / Lq0 / Lq1: sensor wait on/off     |
|----------------------------------------| Lqd: restore mode default sensor wait  |
===================================================================================
```

Closing

```text
===================================================================================
| Save settings with Ps to restore them at boot.                                  |
===================================================================================
```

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

Give each command handler an explicit reply destination. Build a bounded reply and enqueue it on the issuing link, including when telemetry is off. Keep the logger's background destination on buffered USB diagnostics throughout command handling. Use the same severity for an action acknowledgment and any automatic settings summary it returns. For `i`, `s`, `Pd`, link statistics, and other explicit multi-line queries, prefix every line with `[#] ` even when a driver supplies the text. Present `i` as a readable status report with named sections. Use `s` for the current settings and run state, and `Pd` for the saved profile or its absence. Print reusable settings in command form and identify settings that apply at boot or at the next radio start.

End outgoing line-oriented replies, diagnostics, and CSV records with CRLF on USB and BLE. Normalize bare LF in buffered text, including driver-supplied text, and preserve existing CRLF even when it spans separate writes. Apply the same framing during streaming. Input continues to accept CR, LF, or CRLF. Binary and other explicitly framed exports keep their documented encoding.

Stethoscope uses a bounded command reply buffer and separate USB and BLE output queues. It verifies issuing-link replies at `l5` while both links are streaming. [Stethoscope reply and transport implementation](MediBrick_Stethoscope/Stethoscope_Firmware/TaskList.md#3-align-replies-transport-and-ble-lifecycle)

The `i` report should include the following where the platform supports them.

- Firmware and board identity, uptime, wake reason, saved or default profile, and boot setup results.
- Current measurement mode, autostart, output links, bus clock, and sensor power and run states.
- Requested and observed sensor rates, sample age, interrupt and accepted-sample counts, missed samples, read errors, and the last failed operation. For buffered reads, identify the rate observation window and distinguish acquisition timestamps from foreground read-completion times. Report accepted samples or bins before link decimation. Show unavailable for a source loss counter, such as DMA overflow, when the driver does not expose it.
- Where available, report each driver's live state, failure count with its reset scope, failed operation, and underlying status code or short transfer count. Preserve the last error after recovery. Count failures even when warning output is suppressed. Rate-limit repeated reports across rapid fault and recovery cycles, and report recovery once for a reported outage after a valid sample or successful device operation. [Temperature driver status and fault tracking](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md#driver-status)
- Latest per-core CPU busy percentages and main-loop passes per second. Use the RTOS idle runtime where available and identify the observation window. Loop frequency and sensor sample frequency are separate quantities.
- Current free heap, minimum free heap since boot, and largest contiguous free block. Identify the heap region or capabilities being measured. Document the observation window for sampled values.
- Maximum acquisition and panel service times, interrupt-to-read latency where measured, and queue depth, dropped records, and stall recoveries for each transport.

## Telemetry and backpressure

- Publish a field table for each mode and record type. Specify names, units, order, timestamps, valid-data flags, and how missing or stale values appear. Include vector magnitudes alongside components where they help calibration or bench checks. Identify coordinate frames explicitly, such as body XYZ and world North, East, Down on Activity.
- Format each telemetry record once and enqueue whole records independently per transport. Preserve record boundaries on short writes by retiring only accepted bytes. Keep the unsent suffix queued. Bound the bytes written per pass and use nonblocking transport methods where available.
- Bound driver wait time as well as bytes per pass. For ESP32 builds using native USB CDC on boot, call `Serial.setTxTimeoutMs(0)` after `Serial.begin()` when the board core exposes it. Treat `availableForWrite()` as a snapshot. On a zero or short write, retain the unsent bytes and retry on a later pass so acquisition and the BLE pump can run. Apply this to telemetry, replies, and background diagnostics. If a transport has no nonblocking write and can exceed the foreground timing budget, service it from a separate worker with a bounded queue.
- Track USB bus presence separately from host read readiness where the driver exposes both signals. While the bus is present, treat loss of read readiness as backpressure and preserve queued output, including the unsent suffix of any record already started. Resume from the first unsent byte when reads return. Discard the old USB output queue after a confirmed detach, and debounce a bus-presence signal that can briefly fluctuate. On ESP32 hardware CDC, Stethoscope uses `Serial.isPlugged()` alongside host readiness and reports bus presence, readiness, and queue resets in `Lss`. [Stethoscope USB framing fix and bench results](MediBrick_Stethoscope/Stethoscope_Firmware/TaskList.md#bench-stalls)
- On TinyUSB targets where detach reporting can be missed, use a new bus mount or re-enumeration event to identify a new host session. Clear the old session's queued output and partial command before accepting traffic in the new session. Terminal reopen and read backpressure within the same mounted session preserve the queue and framing. [Spirometer TinyUSB qualification](MediBrick_Spirometer/Spirometer_Firmware/TaskList.md#7-verify-the-candidate-and-update-the-guide)
- Reserve room for complete command replies. When a queue fills, drop whole new telemetry records for that link and count the drops. Track reply, diagnostic, and formatter losses separately. A slow or disconnected link must leave acquisition and other links running. Measure reply latency under overload because a reserve protects queue space while replies may still wait behind queued telemetry.
- Bound how much telemetry can queue ahead of a command reply. Set each link's backlog limit using measured reply latency and throughput under the intended workload. When the limit is reached, drop whole new telemetry records and preserve the unsent suffix of any record already started. [Spirometer dual-link and backpressure checks](MediBrick_Spirometer/Spirometer_Firmware/TaskList.md#4-align-command-replies-and-usbble-transport)
- For high-rate BLE text telemetry, consider batching queued records with both a payload limit and a maximum hold time. Send when either limit is reached. When a reply is queued, stop waiting for the batch to fill and drain up to that reply in FIFO order. Preserve record framing and retry only the unsent suffix on short writes. Select the limits using measured notification spacing, queue pressure, and command response time at the brick's full telemetry rate.
- Label transport counters by the stage they observe, such as bytes accepted into a firmware or library queue, notification submissions, or records received by the host. Assess delivery from a host capture. For a stall watchdog, require sustained queued work with no progress for a bounded interval. Record the affected session and verify that peer recovery leaves acquisition and the healthy link running.
- Keep telemetry streams header-free. The `z` family, `.`, `>`, `<`, reconnects, and layout changes leave the stream header-free. One-shot measurement queries return the requested reading or its availability status without an automatic field header.
- Use uppercase `H` without arguments as the sole command for requesting telemetry field headers. Reply on the issuing link, even at `l5` and with acquisition or telemetry stopped. List the fields in transmitted order for each record type in the current configuration. Include units and mark optional fields. If the configuration defines no telemetry records, return a single `[#]` line saying so. Each `H` request returns one reply and leaves acquisition and reporting settings unchanged.
- For new or revised CSV layouts, emit the fields selected by the current mode and settings. When a partially available record has usable data, leave the missing measurement fields blank or use the documented missing-data representation where format compatibility requires it. When a record has no usable measurement data, suppress the numeric row and send a rate-limited availability message. Distinguish a paused or Off session from a requested sensor that has stopped producing valid data. Keep availability messages outside numeric row decimation and out of plots. Verify that `H` matches the emitted layout after changes to modes and optional fields. [Spirometer CSV layouts and no-data behavior](MediBrick_Spirometer/Spirometer_Firmware/Spirometer_Firmware.md#usb-and-ble-commands)
- Keep record tags and field order consistent with the documented format. Display `H` replies and severity messages in the terminal and filter them out before parsing plot data. Test mixed input on USB and BLE for extra samples or channels.

### BLE radio lifecycle

- Use the same 21-character cap for factory BLE names and names loaded from older saved profiles.
- Distinguish a connected BLE peer from one subscribed to reply notifications. Expose subscription readiness in `i` or `Lbs`. Clients that expect a reply wait for notification subscription to complete before sending commands. [Stethoscope BLE reconnect and plotting validation](MediBrick_Stethoscope/Stethoscope_Firmware/TaskList.md#bench-protocol)
- When a peer disconnects or unsubscribes, discard its partial commands and queued replies and telemetry, including pending bytes in the BLE library. If the controller has accepted notifications that cannot be canceled, close the peer connection and wait for it to close before allowing fresh output. Keep the BLE host running during unsubscribe and stall recovery where the stack supports disconnecting only the peer. Continue servicing acquisition and the other transport. [Stethoscope foreground BLE session recovery](MediBrick_Stethoscope/Stethoscope_Firmware/Stethoscope_Firmware.ino#L1293)
- If BLE is already active, re-selecting the active mode leaves the connection in place. When a command or live profile change requires a radio restart, give the command reply a bounded time to drain before closing the peer. Apply the same reply-drain rule before an explicit radio stop, reboot, or sleep.
- Run full stack shutdown from the foreground or a task that owns the BLE lifecycle. Have BLE callbacks signal that task to do the work. Stop accepting new BLE output during the transition, and finish host-task shutdown before freeing controller resources or starting the stack again. Report the resulting live radio state and any failed transition in `i` or `Lbs`.
- Give the peer a bounded grace period to disconnect. If the platform has a verified stack shutdown path that can terminate a lingering peer, an explicit radio stop or restart can use that path after the grace period. Otherwise report the timeout and keep the radio state observable. Document how an incomplete shutdown affects sleep, reboot, and profile application.
- Qualify shutdown on each supported board with the core and BLE library versions used by the build. Document any required board-specific library patch in the firmware guide.

## Saved profiles

- Use a versioned profile. Validate it before applying settings, migrate supported older formats, and supply defaults for new fields. Distinguish a missing profile from an invalid or unsupported one in `Pd`. Document settings that apply immediately, at the next peripheral or radio start, or at reboot. Temperature reads older schemas, preserves calibration, and checks that the complete versioned profile was written. [Temperature profile storage and migration](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.ino#L834)
- `Ps` reports success only after all settings are committed. Keep the last complete profile loadable if a save fails or is interrupted. If there was no saved profile, an interrupted first save must leave either a complete profile or no saved profile. `Pc` clears the saved profile. `Pr` applies factory defaults in RAM and leaves the saved profile available until `Ps` or `Pc`.
- A verified two-slot save is one implementation of the interrupted-save requirement. Spirometer and Stethoscope write the candidate to the inactive slot, read back and verify it, then select it as active. A single-record implementation or another storage strategy is acceptable when it preserves the required recovery behavior. Use the recovery outcome as the acceptance criterion. [Spirometer profile implementation](MediBrick_Spirometer/Spirometer_Firmware/Spirometer_Firmware.md#usb-and-ble-commands)
- `Pl` applies the saved settings while running, including the live radio state and settings. Where a BLE restart is needed, follow the reply and shutdown rules in [BLE radio lifecycle](#ble-radio-lifecycle). Preserve the live acquisition run state where the loaded mode permits it. Retain Off when that is the loaded mode.
- When device configuration fails during boot or profile application, attempt factory defaults for the affected device. Keep settings successfully applied to other devices. If defaults also fail, report the device as unavailable and continue the supported operations. Report the failed operation and which defaults were applied in `i`. Keep commands and diagnostics available during partial failure.
- If a live setting, mode, preset, or profile change is rejected after it has modified hardware, restore the last working configuration and run state for the affected devices. Preserve the prior reporting state and settings that the rejected change was meant to modify. If rollback fails, report the affected device and recovery error in `i` and continue servicing healthy devices. [Stethoscope rollback fault-injection results](MediBrick_Stethoscope/Stethoscope_Firmware/TaskList.md#2-align-commands-help-and-saved-profiles)

## Measurement, startup, and sleep

- Keep the measurement mode, live acquisition state, autostart policy, and link telemetry state independent. At reboot or deep-sleep wake, once power checks pass, `A1` starts acquisition in the saved measurement mode when that mode supports acquisition. `A0` leaves it stopped until requested. A saved Off mode keeps acquisition stopped even with `A1`. While awake in Off, keep commands, status, and battery monitoring active where supported. Telemetry starts off and is enabled separately with the `z` commands.
- Set a board-appropriate factory mode and default autostart policy. Apply saved sensor rates, calibration, and optional peripheral choices before acquisition. A setting such as Activity's `G1` or `G0` controls GNSS immediately and becomes part of the startup profile after `Ps`. The saved choice follows `A0` / `A1`. A temporary stop or sleep preserves the profile.
- Start without waiting for a terminal. Retain the boot report for `i` so a late USB connection or a BLE client can see the startup results.
- Initialize serial and the diagnostic sink before constructing drivers that can log or use hardware from their constructors.
- On bricks with a wake button, use a debounced short press to cycle display pages and a long press to request deep sleep. Match the entry policy to the board's wake mechanism. For level-triggered wake, wait for the wake input to be inactive before entering sleep. For edge-triggered wake, verify that holding and then releasing the button leaves the MCU asleep until a new press. Consume the release of a button still held at wake before accepting page changes or another sleep request. Document the hold time, wake pin, polarity, and any release requirement. [Temperature Firmware button validation](MediBrick_Temperature/Temperature_Firmware/TaskList.md#acquisition-status-display-and-power)
- Before the MCU sleeps, stop streaming and radio work, quiesce acquisition, disable unused interrupt outputs, and put each initialized peripheral into its supported sleep, suspend, or standby mode. Apply the [OLED power-down requirements](#oled-display) on bricks with a display. For switched peripherals, close interfaces and release pins as needed before cutting the main rail, and hold the enable at the required level during sleep. Preserve a separate backup supply if the hardware uses one, as Activity does for GNSS. [Activity GNSS power control](MediBrick_Activity/v2/Activity_Firmware/Activity_Firmware.md#max-m10s-gnss) · [Spirometer boost-enable hold during sleep](MediBrick_Spirometer/Spirometer_Firmware/Spirometer_Firmware.ino#L1335)
- Switch off board-controlled rails that serve no deep-sleep function. On the Adafruit Feather ESP32-S3, use the board-defined `NEOPIXEL_POWER` and `PIN_I2C_POWER` pins for the onboard RGB LED and STEMMA QT. Hold both enables low during deep sleep. Finish peripheral shutdown commands and release SDA and SCL before switching off STEMMA QT. When sleep is canceled or the board wakes, restore the required rails and allow them to settle before restarting their interfaces and reinitializing power-cycled devices. [Adafruit Feather power pins](https://learn.adafruit.com/adafruit-esp32-s3-feather/pinouts)
- Bound shutdown waits. Report a failed peripheral transition, and document when the firmware uses a fallback or cancels sleep. If sleep is rejected after shutdown, restore the peripherals needed by the active session. After wake, bring up the required devices using the saved profile. Verify that the fuel gauge resumes if it was put to sleep.
- For peripherals that remain powered during MCU sleep, apply the full documented standby sequence, including internal analog blocks or bias supplies where applicable. Read back the critical power-state registers before sleep where supported, within the shutdown time budget. Retain the result through wake and show it in `i`. A bus acknowledgment confirms receipt of a command. Qualify the actual sleep current on the populated board. [Stethoscope codec standby and OLED current measurements](MediBrick_Stethoscope/Stethoscope_Firmware/TaskList.md#bench-current)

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

Keep the main `.ino` focused on coordinating the firmware. Board selection, `setup()` and `loop()`, operating modes, power policy, command dispatch, and the operator-facing help and telemetry schema should be easy to find from the sketch. The sketch decides when subsystems start, stop, and report results. Put pin maps and board profiles in a board header when the sketch and standalone tests share them.

Move a subsystem into its own module when it owns a hardware lifecycle, a bus or task, interrupt state, or a substantial algorithm. Common candidates include:

- Sensor acquisition, including device setup, interrupts, FIFO or DMA handling, timestamps, and recovery.
- Peripheral services such as display, battery gauge, or GNSS, including their transactions, retries, and device-specific power sequencing. Give a shared bus a clear owner or arbitration policy.
- Transport mechanics such as USB or BLE queues, bounded writes, and session cleanup.
- Signal processing and calibration that can be exercised independently of command handling and hardware initialization.

Keep related state and operations together in co-located `.h` and `.cpp` files. Expose the operations, configuration, and status the sketch needs, and keep driver objects and internal state in the module. Small sketches can keep simple subsystems inline. Use a shared library when several bricks need the same tested interface.

[Activity sensor, panel, and GNSS modules](Firmware_Comparison.md#source-layout-decision) · [Temperature ADC and driver diagnostics modules](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md#source-layout)

## Acquisition, scheduling, and power

- Give sampling and timestamp capture priority over formatting, transport, and display updates. Keep ISR work bounded to operations such as recording a timestamp, incrementing a count, and signaling the acquisition task. Preserve event counts when wake signals coalesce. Use acquisition timestamps for processing and reports.
- For foreground FIFO or DMA acquisition, drain pending data before applying commands that change its interpretation or servicing optional peripherals. Process a buffered batch with the configuration that produced it. Validate channel order, calibration, and sample or frame limits on each target using the selected driver. Give shutdown and failed initialization a defined cleanup path so acquisition can be retried.
- Give a shared bus a clear owner or arbitration policy. Budget sensor reads, bus timeouts, retries, and optional panel traffic against the shortest sample deadline. Keep display and gauge transfers short enough to fit between sensor reads. Use separate workers where an interface can block for longer than the acquisition deadline, such as Activity's GNSS UART.
- Let the foreground task block when idle. Activity uses a one-tick FreeRTOS delay in idle and GNSS-only modes when no link work is pending. Where active sampling supports it, wait on a data-ready event with a bounded timeout for button, command, and panel service. Choose the timeout from the actual RTOS tick period and the brick's timing budget. Bypass the wait for pending reads, retries, connected-link traffic, export, or shutdown as appropriate.
- Qualify wait behavior for the actual mode, sample rates, bus speed, and connected links before making it the default. Retain the acquisition strategy the hardware needs, including FIFO, DMA, or block processing. Keep decimation downstream so changing the stream rate preserves acquisition and processing rates.
- Verify what a driver's readiness API reports. A configured read size or buffer capacity provides no data-ready signal. Where no event is exposed, qualify a short wait after a read produces no complete samples. Bound it using the effective tick period and acquisition buffer headroom. Skip the wait when the guard fails or command, reply, transport, or panel work is due. Report the effective wait policy and a wait counter when practical. Compare accepted samples, drain gaps, and reply latency with and without the wait. Use measured battery current at matched workloads to establish the effect on battery runtime. [Temperature guarded ADC wait](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.md#active-adc-waiting)
- Check task affinity against the board's available cores. For BLESerial versions whose task pump pins workers to core 1, use polling on single-core ESP32 targets such as the C5. Service `ble.update()` regularly during acquisition and while idle. [Temperature Firmware startup findings](MediBrick_Temperature/Temperature_Firmware/TaskList.md#esp32-c5-implementation-progress)

### Accumulated measurements

- When a firmware derives an accumulated physical measurement from a sampled rate, such as Spirometer volume from flow, integrate accepted samples using their actual elapsed timestamps before link decimation. Define how missing samples or excessive gaps affect the result, and expose an interruption when the result is incomplete. This requirement applies to accumulated measurement channels. Keep Activity's Fusion algorithms and timing under their existing sensor-fusion requirements. [Spirometer volume integration](MediBrick_Spirometer/Spirometer_Firmware/Spirometer_Firmware.md#breath-volume)

### Shared I2C recovery

- Keep the shared bus available while the firmware is awake, including in `m0`. A panel power or service command affects the panel only. Reserve the bus pins when the battery gauge needs them and limit the board’s other features to the pins that remain available. Document those limits in the firmware guide.
- A controller restart uses the current bus clock. After reopening the controller, check the peripherals required by the active configuration and restore applicable device state. Where automatic recovery is supported, use the same controller restart policy as `Lir`. Keep restart attempts bounded. Stethoscope shares the restart path between `Lir` and MPRLS recovery and checks devices in the foreground. [Stethoscope shared I²C recovery](MediBrick_Stethoscope/Stethoscope_Firmware/TaskList.md#4-align-startup-peripherals-and-shutdown)
- Show the active clock, the last controller recovery result, and the outcome for each checked peripheral in `i`. Identify the affected operation and last driver error if a device is unavailable or is using defaults. A controller that reopened successfully can still have an unavailable peripheral.

## OLED Display

### Status page

- Open on Status after cold boot and wake. A short button press advances through a documented page order and wraps to Status. Keep brick-specific measurement, calibration, and clock views accessible. Use consistent alignment and readable text sizes. Size numeric fields for the expected range, including the sign, precision, and unit.
- On a 128 × 32 OLED, use four rows in this order.

  | Row | Contents |
  |---|---|
  | 1 | Measurement mode, actual acquisition state, and battery percentage or `BAT --`. |
  | 2 | USB and BLE readiness where supported, for example `USB RDY  BLE LINK`. Report link readiness independently of telemetry enablement. |
  | 3 | Brick-specific sensor or subsystem health. |
  | 4 | The most useful live value or operating detail. Give active warnings priority over routine values. |

- Use `RUN` for active acquisition with valid data, `WAIT` while awaiting the first valid result, `PAUSE` for stopped acquisition in a selected mode, `OFF` for a disabled mode or device, and `ERR` for a fault. Mark expired readings `STALE` and out-of-range readings explicitly. Use `i` for wake reason, detailed diagnostics, and telemetry state. Adapt the layout to other panel sizes while preserving the order and meaning of the fields.
- Keep application-specific detail accessible, including Activity's motion, pressure, and GNSS views, Spirometer flow and volume, Temperature channel readings, and a promptly accessible large cuff-pressure view on Stethoscope. Activity's GNSS clock keeps UTC time above the date and shows `GNSS NO LOCK` when the fix is unavailable.

### Battery page

- Use the Spirometer layout on a 128 × 32 OLED. Draw the battery outline and terminal with rectangle primitives and fill the icon in proportion to charge from 0 to 100%. Put the two rate bars above the icon. Fill the left bar for discharge and the right bar for charge, with full scale at 10 percentage points per hour in either direction. Show the actual signed rate in `%/h`, voltage in V, and rounded charge percentage to the right. Show `LOW BAT` below 10%. [Spirometer Battery renderer](MediBrick_Spirometer/Spirometer_Firmware/SpirometerPanel.cpp#L109)
- Render from one complete, timestamped gauge sample. Poll the gauge independently of OLED power, the selected page, and redraw frequency. Set and document the poll interval and freshness limit for the brick. Distinguish an unavailable gauge, an expired sample, and an absent battery where the hardware can detect absence. Show an explicit availability message in place of numeric values and bars when the sample is invalid. Use the separate battery protection requirements for shutdown decisions.

### Scheduling and changed-region transfers

- Service acquisition before optional panel work. On a shared sensor bus, start a panel or gauge step only when enough time remains before the next sensor deadline. Recheck the available interval after rendering if rendering and transfer occur in the same pass. For interrupt- or FIFO-driven acquisition, account for pending reads and buffer headroom when choosing the budget. Keep bus ownership and scheduling appropriate to the brick. [Activity panel scheduling](MediBrick_Activity/v2/Activity_Firmware/Activity_Firmware.ino#L3734)
- Render from cached state and cap the refresh rate. Skip unchanged frames and favor the latest state when multiple ordinary refreshes are pending. Give button feedback and sleep notices priority over routine refreshes within the acquisition budget.
- For SSD1306 updates, adopt Temperature's changed-region approach. Compare the desired framebuffer with the bytes known to have reached the display, and skip unchanged regions. Record a region as sent only after its address and data writes succeed. After initialization, reset, bus recovery, or a failure that leaves display contents uncertain, mark the affected contents unknown and resynchronize. Merge nearby changed regions or send a full frame in bounded bursts when that costs less on the bus. Include address-window commands and I²C overhead when estimating the cost. [Temperature region transfer](MediBrick_Temperature/Temperature_Firmware/Temperature_Firmware.ino#L2654)
- Split startup, recovery, and frame transfers into bounded bus steps. Budget the total time of all transactions in a step, including any address-window command and the following payload. Select payload size, timeout, and retry backoff for the board, clock, and acquisition workload. Let sensor work run between steps and back off repeated failures on missing optional devices. Expose OLED and gauge state, error counts, and service timing in `i`, including failed attempts.
- Qualify each port under matched acquisition and link loads with the OLED off, on a steady page, during repeated page changes, and during a panel or gauge fault. Check that unchanged frames generate no frame writes, small changes send fewer bytes than a full update, and dense changes and recovery stay within the acquisition budget. Record OLED bytes and longest service time, button-to-visible latency, and the brick's sample gaps, missed reads, or FIFO overflows. Use the Spirometer layout as the visual baseline and Activity's shared-bus workload to exercise the scheduling rule.

### OLED power-down and recovery

- Before deep sleep, finish or cancel pending OLED frame transfers and apply the controller's documented power-down sequence while its bus is still available. For SSD1306 panels configured to use the internal charge pump, send `0xAE` to turn off the display, then `0x8D 0x10` to disable the pump. Restore the bus before initializing the display on wake. Enable the pump with `0x8D 0x14` before sending `0xAF` to turn the display on. If sleep is canceled, restore the display state selected for the active session. [SSD1306 charge-pump power sequence](https://www.olimex.com/Products/Modules/LCD/MOD-OLED-128x64/resources/SSD1306.pdf#page=29)
- Use bounded shutdown transactions and report a failed OLED power transition in `i`, including failures that occurred just before sleep. Where the OLED supply is switched, follow the panel's power sequencing and account for backfeed through signal lines while the supply is off. Check for pull-ups that remain powered independently of the display rail. Keep the shared I²C bus available to other peripherals during awake operation.
- Include OLED power-down and recovery in the affected firmware's `TaskList.md`. Verify that the panel returns to the expected page on wake and that healthy shared-bus devices resume. On battery-powered bricks, characterize sleep current with the OLED fitted and USB disconnected. Compare the I²C pull-up voltage drops and the current with the panel disconnected where practical if the fitted panel draws more than expected. [Stethoscope sleep current measurements](MediBrick_Stethoscope/Stethoscope_Firmware/TaskList.md#bench-current)

## Validation for a new brick or firmware port

Each MediBrick firmware requires bench tests with explicit pass criteria. When creating, updating, or porting a firmware, create or update `TaskList.md` in the same directory as the firmware sketch. An AI assistant working on the firmware must propose bench tests and pass criteria for the affected behavior and add them to that task list. Account for supported boards and peripherals, and mark inapplicable checks with a reason. Keep firmware-specific procedures, target values, and results in the firmware’s task list.

For each proposed bench test, record the firmware build, board variant and options, dependency versions, hardware and host setup, starting profile, workload, procedure, measurements, and pass criteria. Set criteria before the qualification run. Derive timing, throughput, and power limits from the hardware and workload or from a matched baseline. If a limit is unknown, add a characterization run and use its results to propose a limit. Keep build, host, and live-device results distinct and leave unrun or inconclusive checks open.

Include these recurring checks when applicable.

- **Cold boot and settings recovery.** Compile the supported board configurations. On hardware, cold boot with the USB monitor closed, verify the console responds, and check that saved mode and autostart settings are restored with telemetry off.
- **Sleep and wake.** Test from active and idle states using the board’s wake mechanism. Verify the expected hold or release behavior, recovery of the saved profile and required peripherals, and return to the Status page when fitted. For battery-powered boards, measure the populated board’s sleep current with USB disconnected against the board’s power budget or a matched baseline. Include low-voltage shutdown and restart for boards that support it.
- **Acquisition and links.** Verify acquisition and telemetry under the expected workload, including reply routing and record integrity. Check USB framing when host reads pause and resume while the bus stays attached. After a confirmed detach and reconnect, check that queued output from the previous USB session is discarded. For BLE, verify that the first command sent after notification subscription receives its reply on initial connection and reconnect. Where multiple links are supported, verify that the healthy link and acquisition continue when the other link stalls or reconnects.
