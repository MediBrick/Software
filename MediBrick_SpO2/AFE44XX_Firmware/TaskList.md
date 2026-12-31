# AFE44XX firmware harmonization

Baseline and rollback source are in [AFE44XX_Firmware_legacy](../AFE44XX_Firmware_legacy/AFE44XX_Firmware_legacy.ino). Implement against the [MediBrick Firmware Specifications](../../Frimware_Specifications.md), using the existing AFE44XX driver and optical configuration. This sketch reports red and IR photoplethysmography ADC counts. Pulse-oximetry estimation and calibration are outside this firmware port.

| Specification area | Legacy behavior | Port work |
|---|---|---|
| Board and startup | Classic ESP32 GPIOs used even in Feather builds, five-second terminal wait, starts AFE and runs diagnostics at boot | Add board profiles and non-conflicting wake inputs. Preserve optical defaults, add AFE readiness and independent mode, run, autostart, and report state. |
| Commands and transport | Legacy aliases and labeled tab-separated data, direct logger routing, byte-at-a-time writes, whole-radio stall restart | Implement shared command spellings, versioned help, header-free CSV with `H`, bounded reply and telemetry queues, per-link decimation, and foreground BLE session cleanup. |
| Profiles | Schema 1 writes keys independently and reports success without checking writes | Import schema 1 and save complete versioned records with checked writes and readback. Validate values before applying and restore prior state on checked failures. |
| Acquisition | Driver's single volatile ready flag coalesces edges, rate calculated from foreground loop time | Count and timestamp DRDY edges, reject a register snapshot interrupted by another edge, and report measured rates and losses. Preserve channel mapping, SPI and hardware averaging. |
| OLED and fuel gauge | Worker does full-frame OLED writes and independently publishes gauge fields. Display is not in the shared layout. | Keep a single I²C owner in a worker separate from SPI, reuse the common Status, Battery and region renderer, publish complete fresh gauge samples, and add bounded recovery and timing diagnostics. |
| Shutdown | Unbounded transport flushes, gauge sleep, OLED display-off only, USB CDC readiness used for low-battery policy | Use bounded shutdown and OLED pump-off, preserve wake behavior, and require a qualified external-power indication before enabling automatic cutoff. |

## Implementation and offline check

- [x] Copy the legacy sketch and guide into their own Arduino sketch folder and verify both copies with `cmp`.
- [x] Implement the updated board map, AFE configuration and acquisition, transport and command migration, saved profiles, OLED and gauge service, and shutdown sequence. The Feather keeps the assembly's AFE signals and reserves A5/GPIO8 for the firmware's active-low wake button. The original GPIO4 button collided with Feather SCL; Thing Plus C keeps GPIO4.
- [ ] Qualify or finish deeper parity items as bench evidence permits. Compare active scheduling and current before adding a sensor wait mode. Extend chip/board diagnostics with detailed per-peripheral I²C fault codes, and qualify detach detection, congestion bounds, and profile rollback on hardware. The bridge UART is fixed at 500000 baud, and link payload-estimate commands are outside this candidate.
- [x] Update the operator guide with the pin map, legacy command migration, CSV layout, build options, and validation limits.
- [x] Compile the updated sketch for Feather ESP32-S3 with and without PSRAM using Hardware CDC, the no-PSRAM Feather using TinyUSB, and the ESP32 Thing Plus C. Compile the archived sketch for the documented PSRAM Feather Hardware CDC profile. These are source and build checks, with no upload.
- [x] Run the [AFE44XX host checks](../tests/run_host_tests.py) for argument and profile validation, bounded whole replies, and CRLF diagnostics. Run the [shared OLED transfer regression](../../MediBrick_Spirometer/tests/panel_transfer_test.cpp) with the Spirometer host suite.
- [x] Replace numeric hardware toggles with explicit `Xt` setters. The host checks passed for all seven on/off pairs, repeated commands, rejected numeric toggles, and LED drive register readback. The four updated board and USB configurations compiled.
- [x] Check the help and guide against the command dispatcher. The host check renders the entire literal bordered menu with CRLF and comment prefixes and verifies that it fits in one reply. Live help on USB and BLE at `l5` remains a bench check.

## Bench qualification

Record exact board, core and dependency versions, profile, bus speeds and workload before each run. Set timing and current acceptance limits from a matched baseline where limits are unavailable.

- [ ] Check the explicit `Xt` commands on an AFE4490. Verify that repeating a command leaves the same state, that shared gain uses LED2 when the two receiver settings differ, and that disabling a required power block or bypassing the internal ADC stops sampling. Restore those settings and confirm that `>` resumes acquisition. Check the transmitter reference and drive registers after boot and after applying settings.
- [ ] Verify the populated board pin map, SPI clock, GPIO wake polarity, and optional alarm inputs. Test cold boot with the USB monitor closed, both autostart states, saved Off, and no unexpected telemetry. Confirm `i` identifies an absent AFE while commands remain available.
- [ ] With an optical fixture, compare red, IR, both ambient values and both raw values with the legacy sketch at matched settings. Check order and signed counts. Compare measured DRDY rate, accepted sample rate, missed edges, and mixed-frame rejections with OLED off, on a steady page, and during page cycling. Repeat at the intended fastest rate and with USB and BLE active. Qualify timing and averaging from measurements.
- [ ] Qualify `m2` and `m3` with captured optical pulses. Confirm both channels' polarity and the maximum-to-minimum pairing, compare AC/DC and IR trough intervals against offline calculations, and verify optional field positions on USB and BLE with different link decimation factors and during panel refresh.
- [ ] At `l5`, verify `?`, `H`, `i`, `s`, `Pd`, and link queries on both links. Check that a slow USB or BLE peer drops only whole new telemetry rows, that an attached USB pause retains framing, and that actual detach or BLE unsubscribe clears the old session. Verify acquisition and the healthy link continue.
- [ ] Load a schema-1 profile from an actual legacy device. Compare optical settings and BLE name, then save, reboot, load, restore defaults, and clear. Interrupt a save and verify that the last complete record or a complete new record loads.
- [ ] Exercise no OLED, missing gauge, partial read, 100/400 kHz, `Lir`, OLED power/contrast, signed charge-rate bars and stale messages. Verify independent recovery and compare OLED I²C bytes, transaction maxima, panel latency, and DRDY loss to baseline.
- [ ] Verify manual sleep and wake with USB disconnected. Measure GPIO hold, OLED charge-pump shutdown, AFE power-down, Feather rail levels and populated-board sleep current. Automatic cutoff remains deferred until a board-qualified external-power indication and protected power setup are available.


## Modifications

Yes, I read `Frimware_Specifications.md`, compared it with the legacy AFE44XX sketch, and created a [TaskList.md](/home/uutzinger/Documents/GitHub/MediBrick/Software/MediBrick_SpO2/AFE44XX_Firmware/TaskList.md). I then implemented a first pass in the same session. **I completed that pass without bench tests.** The legacy and updated sketches compiled, and the host tests covered parsing, profile validation, and output framing. No board was flashed. The SpO₂ changes are still local and uncommitted.

**The help screen is a real miss.** I replaced the legacy bordered menu with a condensed command list. It has the new version and command spellings, but it does not meet the specification’s requirement for one bordered menu with consistent columns, grouped commands, and useful ranges, defaults, and notes. I also marked the implementation task complete too broadly. [Current help](/home/uutzinger/Documents/GitHub/MediBrick/Software/MediBrick_SpO2/AFE44XX_Firmware/AFE44XX_Firmware.ino:786) · [Help specification](/home/uutzinger/Documents/GitHub/MediBrick/Software/Frimware_Specifications.md:77)

| Area | What I kept or changed |
|---|---|
| Optical acquisition | Kept the AFE44XX driver, optical defaults, and all six signed readings: red and IR, their ambient values, and their raw values. **Added DRDY timestamps, missed-edge accounting, and rejection of reads interrupted by a new edge**. The channel mapping still needs a matched bench comparison. |
| Engineering controls | Kept receiver gain, feedback capacitor and resistor, filter and ambient settings, LED drive controls, hardware averaging, alarm and power controls, and RAM snapshots. **The timing-factor range changed, and disabling RX, TX, or AFE power can now pause acquisition**. |
| Commands and diagnostics | Migrated `zz` to cached `P` and the BLE settings to the shared command spellings. Changed live output from labeled text to CSV. `s`, `h`, `t`, `r`, and `p` still exist, but their output or behavior changed. In particular, `h` now checks timing-register readback and omits the legacy driver self-check. |
| Profiles, OLED, and power | Added legacy-profile migration, independent acquisition and reporting, the common Status and Battery pages, and changed-region transfers. Changed the Feather button pin to A5/GPIO8 and disabled automatic low-battery shutdown pending a qualified external-power signal. |

So this was a **behavioral port**, and several legacy workflows still need a command-by-command parity review before bench qualification. The [legacy sketch](/home/uutzinger/Documents/GitHub/MediBrick/Software/MediBrick_SpO2/AFE44XX_Firmware_legacy/AFE44XX_Firmware_legacy.ino) is available byte-for-byte as the baseline.
