# MAX30001G Firmware Tasks

Compared firmware 2.0.0 with the [shared firmware specification](../../Frimware_Specifications.md), last updated in `01627d7` at the time of this review. The [legacy sketch](../MAX30001G_Firmware_legacy/MAX30001G_Firmware_legacy.ino) and its guide and original tasks preserve the starting point. The [Activity comparison](../../Firmware_Comparison.md#transport-backpressure) identified the original backpressure work.

Checked implementation items below describe the candidate source. The bench section tracks live qualification.

## Transport, framing, and BLE sessions

- [x] Reject oversized ECG/BIOZ/R-to-R records before enqueueing. Count complete records dropped independently for USB and BLE. Keep formatter, transport, AFE FIFO, and pending R-to-R losses distinct.
- [x] Drain bounded USB blocks and BLE `writeNonBlocking()` writes. Retire only accepted bytes, cap the telemetry backlog, and reserve a complete reply even with telemetry off. Keep driver's background destination independent of command dispatch. Normalize CRLF and retain an in-progress suffix through same-session backpressure.
- [x] Queue a complete BIOZ scan on each selected link with its existing CSV column order and optional reliability. Keep queued data through measurement stop or scan completion. Count an export rejected in full or abandoned at session loss and make that visible in status.
- [x] Detect confirmed USB detach and TinyUSB mount changes. Reset partial commands and queued output on session turnover. Distinguish BLE peer connection from subscription, drop old-session data on disconnect or unsubscribe, recover a stalled peer without stopping the other link, and drain lifecycle replies for a bounded time before shutdown.
- [x] Add per-link accepted bytes, queue depth, record/reply/diagnostic drops, session resets, and BLE stall recoveries to `i` and transport status.

## Commands, acquisition, and persistence

- [x] Align the versioned help, `H`, `m`/`m0`, `A`, `Pr`, canonical BLE commands, per-link decimation/status/rate/throughput, and OLED/I²C controls. Retire `Ln`, `Lm`, `Lt`, and `Lta`. Preserve the AFE-specific mode numbers and engineering controls. Validate full input before changing state.
- [x] Start without waiting for a terminal and retain boot results for `i`. Keep mode, run state, autostart, and link telemetry independent. Service pending AFE data before commands. Document grouped sample records, optional R-to-R and spectrum fields, and missing data.
- [x] Migrate existing calibration and radio settings into a validated complete profile. Commit with interrupted-save recovery, show the saved profile with `Pd`, apply it with `Pl`, and preserve the prior configuration on a rejected live apply. Keep register snapshots separate.
- [x] Report observed FIFO drain rates, accepted samples or bins, sample age, interrupt-service flags, service gaps, per-core idle-runtime estimates where exposed, and heap status. The driver does not expose per-sample timestamps, lost-sample totals, or exact ISR edge counts.
- [ ] Characterize active polling at the fastest ECG and BIOZ rates. Qualify any active wait policy against measured FIFO headroom and link latency before exposing `Lq`. The current candidate uses foreground polling while acquiring and a one-tick delay when idle.

## Panel, shared I²C, and sleep

- [x] Open on Status and keep ECG/BIOZ detail and Battery pages. Use the shared changed-region transfer and battery layout. Keep gauge sampling independent of display service, preserve bus ownership across clock/recovery commands, and expose failures and timing in `i`.
- [x] Publish complete fresh gauge samples and use voltage-based cutoff and low-battery wake hysteresis. Preserve the active-high D9 wake behavior and consume the wake press. Use USB bus presence and charge-rate indication unless a dedicated VBUS input is configured.
- [x] Bound AFE, BLE, panel and gauge shutdown. Read back AFE standby, disable the SSD1306 charge pump, release the I²C bus, and hold Feather rails off.

## Bench qualification

Use an Adafruit Feather ESP32-S3 and MAX30001G brick with the board options, exact library versions, host capture software, saved profile, and bench supply/load recorded for each run. Use a simulator or known dummy impedance for AFE bench inputs. Pressure reference and accumulated-measurement integration do not apply.

- [ ] Cold boot and wake without a terminal, using saved `m0 A1`, `m3 A0`, and `m3 A1` profiles. Pass if Off and autostart remain independent, telemetry always starts disabled, late `i` retains startup results, and `?` and `H` work at `l5` over either link.
- [ ] Test migration, failed/interrupted save, invalid commands, and AFE configuration faults. Pass if the previous complete profile survives a failed save, `Pd` shows stored rather than edited values, rejected commands preserve state, and the healthy console and peripherals remain available.
- [ ] Capture maximum-rate ECG, combined ECG/BIOZ/R-to-R, and short/full scans with USB only, BLE only, and both. Pause USB reads while attached, physically detach/re-enumerate, and disconnect/unsubscribe or stall BLE while issuing commands on the healthy link. Pass if retained records have complete CRLF framing, no old session suffix or partial commands leak, `H` matches the captured fields, and the first command after subscribing receives its reply. A scan must arrive with the expected usable bins and completion marker or show an incomplete-export counter. Check that unusable bins and missing values match the guide. Record queue depth, reply latency, FIFO events, accepted bytes, drops, and peer recovery.
- [ ] Characterize maximum foreground acquisition gap and command latency on the legacy build and candidate at matched workloads. Derive the allowed gap from FIFO headroom at the fastest rate and set the per-link reply budget from the measured throughput before qualification. Pass if stressing one output does not cause additional AFE FIFO loss or prevent commands on the healthy link.
- [ ] Exercise OLED Off, static pages, repeated changes, and disconnected gauge/panel at 100 and 400 kHz. Pass if static screens generate no frame traffic, small changes send less than a full frame, recovered devices restore current settings, and acquisition meets the matched workload criterion. Record transferred bytes, max I²C step time, button-to-visible latency, and FIFO events.
- [ ] Verify D9 long press/release, wake, both battery thresholds, USB with terminal closed, power-only charging, failed gauge reads, and sleep standby readback. Pass if an old or incomplete gauge sample cannot trigger or clear a voltage decision, the wake press causes no page change, Status returns with working peripherals, and sleep current meets the populated-board budget established during characterization.

## Build and host results

Arduino CLI 1.4.1, ESP32 core 4.0.0, MAX30001 driver 1.4.2, BLE Serial - NUS 2.2.0, NimBLE-Arduino 2.6.1, UUtzinger_RingBuffer 2.1.1, UUtzinger_logger 3.0.0, Adafruit GFX 2.0.1, Adafruit BusIO 1.17.4, and SparkFun MAX1704x 1.0.4.

| Feather ESP32-S3 build | USB configuration | Program bytes | Static RAM bytes |
|---|---|---:|---:|
| Legacy baseline | Hardware CDC/JTAG, CDC on boot | 755261 | 63292 |
| Firmware 2.0.0 | Hardware CDC/JTAG, CDC on boot | 763185 | 99196 |
| Firmware 2.0.0 | TinyUSB, CDC on boot | 828809 | 131628 |
| Firmware 2.0.1 release candidate | Hardware CDC/JTAG, CDC on boot | 764565 | 99196 |
| Firmware 2.0.1 release candidate | TinyUSB, CDC on boot | 830209 | 131628 |

- [x] Both USB configurations built for the 2.0.0 and 2.0.1 candidates. The legacy Hardware CDC build also passed. Compared the renamed legacy sketch, guide, and original tasks byte-for-byte with the starting files.
- [x] Host checks passed for record admission and reply reserve, zero/short-write suffix retention, separate link queues, spectrum reset accounting, independent decimation, CRLF across writes, oversized command handling and reader reset, and unchanged, changed, and failed OLED frame transfers.
- [x] A host simulation of the profile code passed legacy migration and BLE name truncation, persistence of mode/autostart/decimation, invalid settings rejection, interrupted first save, and failed write, readback, or selector update after a successful save.
- [x] Repeated the host queue and profile checks for 2.0.1. The 79-line help fits the 8 KiB reply buffer. Verified the guide's local links, image descriptions, and diagram files.
- [ ] Bench results pending. There was no accessible serial device. Real NVS interruption, acquisition timing and losses, USB/BLE sessions, OLED/gauge recovery, external-power detection, and populated-board sleep current remain open. The 4 KiB telemetry backlog and the default USB/BLE throughput estimates are initial values for characterization.
