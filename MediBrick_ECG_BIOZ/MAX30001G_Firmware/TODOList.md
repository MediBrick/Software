# MAX30001G Firmware Tasks

## Transport backpressure

See the [Activity firmware comparison](../../MediBrick_Activity/v2/Activity_Firmware/Firmware_Comparison.md#transport-backpressure) for the source review and host checks.

- [ ] Reject oversized ECG/BIOZ/R-to-R records before enqueueing. Reserve room for CRLF during formatting and count complete records dropped independently for USB and BLE. Keep transport drops distinct from AFE FIFO losses and pending R-to-R overflow.
- [ ] Replace the byte-at-a-time drains with bounded USB block writes and BLE `writeNonBlocking()`. Consume only the bytes each link accepts. Keep servicing the AFE and the other link when a write returns zero or accepts a partial chunk.
- [ ] Queue command replies on the issuing link with reserved capacity, including when its telemetry is disabled. Restore the logger’s firmware sink after dispatch. Queue BIOZ spectra on the selected data links with their existing columns and order. Keep scan completion and measurement stop from clearing queued spectrum records, and define how an incomplete spectrum is reported if a link stalls or disconnects.
- [ ] Report per-link queued bytes, bytes accepted by the transport, complete records dropped, and BLE stall restarts in `i`.
- [ ] Exercise ECG, combined ECG/BIOZ with R-to-R, and BIOZ scans with USB only, BLE only, and both. Stall and reconnect each link while issuing commands on the other. Verify row framing and scan completion, and record command latency, AFE FIFO losses, output drops, and BLE recovery.
