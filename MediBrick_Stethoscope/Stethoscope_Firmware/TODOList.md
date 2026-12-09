# Stethoscope Firmware Tasks

## Transport backpressure

See the [Activity firmware comparison](../../MediBrick_Activity/v2/Activity_Firmware/Firmware_Comparison.md#transport-backpressure) and the [existing link tests in the design](Design.md).

- [ ] Keep the audio task’s existing block batches, whole-line drop counters, and chunked nonblocking BLE drain. Route command replies through bounded per-link output with room reserved for a complete help or status reply, including when telemetry is off.
- [ ] Account for the audio task and foreground both producing output when reserving space. Finish a partially sent record before writing a reply. Keep the BLE stop and restart paths able to deliver their acknowledgements within a bounded wait, and discard stale output on peer changes.
- [ ] Check the drain budget under sustained overload. Keep the audio block cadence and pressure servicing stable while the foreground handles commands on a slow link. Keep unattended logs on USB and frame them between complete data records.
- [ ] Repeat the existing link overload tests with simulated tones and pressure enabled. Exercise USB and BLE stalls, short writes, and reconnects in both orders. Compare raw receiver captures with the send and drop counters in `i` to resolve the earlier Fast-mode rate discrepancy, and record command latency, audio timing, and pressure errors.
